#include "ros2_control_blue_reach_5/dynamics_validation.hpp"
#include "ros2_control_blue_reach_5/arm_actuator_model.hpp"
// Copyright (C) 2024 Edward Morgan
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Affero General Public License as published by
// the Free Software Foundation, either version 3 of the License, or (at your
// option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU Affero General Public License for more details.
//
// You should have received a copy of the GNU Affero General Public License
// along with this program. If not, see <https://www.gnu.org/licenses/>.

#include "ros2_control_blue_reach_5/reach_system_multi_Interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <random>
#include <sstream>

#include "ros2_control_blue_reach_5/device_id.hpp"
#include "ros2_control_blue_reach_5/mode.hpp"
#include "ros2_control_blue_reach_5/packet_id.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace casadi;

namespace ros2_control_blue_reach_5
{
  namespace
  {
    constexpr double kTorqueCurrentZeroEpsilon = 1.0e-9;

    double dense_vector_value(const casadi::DM &matrix, const std::size_t index)
    {
      const std::size_t rows = static_cast<std::size_t>(matrix.size1());
      const std::size_t cols = static_cast<std::size_t>(matrix.size2());
      if (rows == 1 && index < cols)
      {
        return static_cast<double>(matrix(0, static_cast<int>(index)).scalar());
      }
      if (cols == 1 && index < rows)
      {
        return static_cast<double>(matrix(static_cast<int>(index), 0).scalar());
      }
      throw std::out_of_range("CasADi output is not a vector with the requested index");
    }

    std::vector<double> dense_vector(const casadi::DM &matrix, const std::size_t expected_size)
    {
      std::vector<double> values;
      values.reserve(expected_size);
      for (std::size_t i = 0; i < expected_size; ++i)
      {
        values.push_back(dense_vector_value(matrix, i));
      }
      return values;
    }
  } // namespace

  ReachSystemMultiInterfaceHardware::~ReachSystemMultiInterfaceHardware()
  {
    stop_background_work();
  }

  bool ReachSystemMultiInterfaceHardware::select_state_estimator()
  {
    const auto &parameters = get_hardware_info().hardware_parameters;
    const auto option = parameters.find("state_estimator");
    const std::string selected = option == parameters.end() ? "kinematic_kalman" : option->second;
    if (selected != "kinematic_kalman" && selected != "disturbance_ekf") {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "state_estimator must be kinematic_kalman or disturbance_ekf");
      return false;
    }
    if (selected == "disturbance_ekf") {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "state_estimator=disturbance_ekf is unsupported for the physical arm: "
        "its augmented observer is uncalibrated shadow diagnostics, not validated state feedback. "
        "Use kinematic_kalman for physical-arm operation.");
      return false;
    }
    disturbance_estimator_enabled_ = false;
    RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
      "Arm state estimator: %s%s", selected.c_str(), disturbance_estimator_enabled_ ? " (disturbance shadow only)" : "");
    return true;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_init(
      const hardware_interface::HardwareComponentInterfaceParams &params)
  {
    if (
        hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
    // Access the name from the HardwareInfo
    system_name = get_hardware_info().name;
    RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "System name: %s", system_name.c_str());

    // Print the CasADi version
    std::string casadi_version = CasadiMeta::version();
    RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "CasADi version: %s", casadi_version.c_str());
    if (!select_state_estimator()) return hardware_interface::CallbackReturn::ERROR;
    // Use CasADi's "external" to load the compiled dynamics functions
    utils_service.current2torqueMap = utils_service.load_casadi_fun("current_to_torque_map", "libC2T.so");
    utils_service.torque2currentMap = utils_service.load_casadi_fun("torque_to_current_map", "libT2C.so");
    utils_service.forward_kinematics = utils_service.load_casadi_fun("fkeval", "libFK.so");
    utils_service.manip_Exkalman_update = utils_service.load_casadi_fun("ekf_update_fresh", "libmEKF_next.so");
    active_arm_model_.clear();
    arm_observer_worker_.reset();
    arm_observer_.reset();
    if(!active_arm_model_.empty()){arm_observer_.parameters=casadi::DM(active_arm_model_);std::copy(active_arm_model_.begin(),active_arm_model_.end(),arm_observer_.model.begin());}
    arm_observer_.predict = casadi::Function();
    arm_observer_.update = casadi::Function();
    if (disturbance_estimator_enabled_) {
      arm_observer_.predict = utils_service.load_casadi_fun(
        "arm_disturbance_ekf_predict_locked", "libmDisturbanceEKF_next.so");
      arm_observer_.update = utils_service.load_casadi_fun(
        "arm_disturbance_ekf_update_limited", "libmDisturbanceEKF_next.so");
      RCLCPP_WARN(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Augmented arm EKF enabled in SHADOW mode: nominal model/noise require hardware calibration; compensation admission disabled");
    }
    disturbance_metadata_.reset();
    { std::lock_guard<std::mutex> lock(access_async_states_); identification_.reset(); }
    utils_service.forward_kinematics_com = utils_service.load_casadi_fun("fkcomeval", "libFKcom.so");
    robot_prefix = get_hardware_info().hardware_parameters.at("prefix");
    const std::array<std::string,5> expected_axes{"e","d","c","b","a"};
    if (get_hardware_info().joints.size()!=expected_axes.size()) {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Arm EKF requires five joints in e,d,c,b,a order");
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (std::size_t i=0;i<expected_axes.size();++i) {
      if (get_hardware_info().joints[i].name!=robot_prefix+"_axis_"+expected_axes[i]) {
        RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
          "Unexpected arm joint order: %s", get_hardware_info().joints[i].name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    cfg_.serial_port_ = get_hardware_info().hardware_parameters.at("serial_port");
    cfg_.state_update_freq_ = std::stoi(get_hardware_info().hardware_parameters.at("state_update_frequency"));
    const int requested_poll_hz = cfg_.state_update_freq_;
    try
    {
      cfg_.state_update_freq_ = SerialBudget::poll_rate(requested_poll_hz);
    }
    catch (const std::invalid_argument &error)
    {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "%s", error.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
      "Serial budget: requested polling=%d Hz, effective polling=%d Hz, command batches <=%d Hz; 115200 baud",
      requested_poll_hz, cfg_.state_update_freq_, SerialBudget::max_command_hz);

    hw_joint_struct_.reserve(get_hardware_info().joints.size());

    control_level_.resize(get_hardware_info().joints.size(), mode_level_t::MODE_DISABLE);
    claimed_modes_.resize(get_hardware_info().joints.size());
    feedback_clocks_.resize(get_hardware_info().joints.size());
    for (const auto &joint : get_hardware_info().joints) joint_names_.push_back(joint.name);
    RCLCPP_INFO(
        rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "Hardware update rate is %u Hz", static_cast<int>(cfg_.state_update_freq_));

    for (const hardware_interface::ComponentInfo &joint : get_hardware_info().joints)
    {
      std::string device_id_value = joint.parameters.at("device_id");
      double default_position = stod(joint.parameters.at("home"));
      uint8_t device_id = static_cast<uint8_t>(std::stoul(device_id_value, nullptr, 16));
      RCLCPP_INFO(
          rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "Configured joint %s with device ID %u; communication not yet verified",
          joint.name.c_str(), static_cast<unsigned int>(device_id));

      double max_effort = stod(joint.parameters.at("max_effort"));
      bool positionLimitsFlag = stoi(joint.parameters.at("has_position_limits"));
      double min_position = stod(joint.parameters.at("min_position"));
      double max_position = stod(joint.parameters.at("max_position"));
      double max_velocity = stod(joint.parameters.at("max_velocity"));
      double soft_k_position = stod(joint.parameters.at("soft_k_position"));
      double soft_k_velocity = stod(joint.parameters.at("soft_k_velocity"));
      double soft_min_position = stod(joint.parameters.at("soft_min_position"));
      double soft_max_position = stod(joint.parameters.at("soft_max_position"));
      double kt = stod(joint.parameters.at("kt"));
      if (!std::isfinite(kt) || kt <= 0.) {
        RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
          "Invalid current-per-torque calibration for %s", joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      double forward_I_static = stod(joint.parameters.at("forward_I_static"));
      double backward_I_static = stod(joint.parameters.at("backward_I_static"));

      Joint::State initialState(default_position);
      Joint::Limits jointLimits{.position_min = min_position, .position_max = max_position, .velocity_max = max_velocity, .effort_max = max_effort};
      Joint::SoftLimits jointSoftLimits{.position_k = soft_k_position, .velocity_k = soft_k_velocity, .position_min = soft_min_position, .position_max = soft_max_position};
      Joint::MotorInfo actuatorProp{.kt = kt, .forward_I_static = forward_I_static, .backward_I_static = backward_I_static};
      hw_joint_struct_.emplace_back(joint.name, device_id, initialState, jointLimits, positionLimitsFlag, jointSoftLimits, actuatorProp);
      // ReachSystemMultiInterface has exactly 19 state interfaces
      // and 6 command interfaces on each joint

      if (joint.command_interfaces.size() != 6)
      {
        RCLCPP_FATAL(
            rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "Joint '%s' has %zu command interfaces. 6 expected.", joint.name.c_str(),
            joint.command_interfaces.size());
        return hardware_interface::CallbackReturn::ERROR;
      }

      if (joint.state_interfaces.size() != 27)
      {
        RCLCPP_FATAL(
            rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "Joint '%s'has %zu state interfaces. 27 expected.",
            joint.name.c_str(),
            joint.state_interfaces.size());
        return hardware_interface::CallbackReturn::ERROR;
      }
    };

    for (const hardware_interface::ComponentInfo &gpio : get_hardware_info().gpios)
    {
      // Same disturbance telemetry contract as the simulated arm.
      if (gpio.state_interfaces.size() != 190)
      {
        RCLCPP_FATAL(
            rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "GPIO '%s'has %zu state interfaces. 190 expected.", gpio.name.c_str(),
            gpio.state_interfaces.size());
        return hardware_interface::CallbackReturn::ERROR;
      }
      // ReachSystemMultiInterfaceHardware has exactly 0 gpio command interfaces
      if (gpio.command_interfaces.size() != 0)
      {
        RCLCPP_FATAL(
            rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "GPIO '%s'has %zu command interfaces. 0 expected.", gpio.name.c_str(),
            gpio.command_interfaces.size());
        return hardware_interface::CallbackReturn::ERROR;
      }
    };
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_configure(const rclcpp_lifecycle::State &)
  {
    // Start the driver
    try
    {
      driver_.start(cfg_.serial_port_);
      driver_started_ = true;
      command_fault_ = false;
      feedback_dropout_ = false;
      disable_requested_.store(false);
      disable_completed_.store(true);
      inhibit_motion_.store(true);
    }
    catch (const std::exception &e)
    {
      RCLCPP_FATAL( // NOLINT
          rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
          "Failed to configure serial port %s: %s", cfg_.serial_port_.c_str(), e.what());

      return hardware_interface::CallbackReturn::ERROR;
    }

    // The driver retains subscriptions across lifecycle reconfiguration.
    if (!feedback_callbacks_registered_)
    {
      // Register callbacks for joint states
      driver_.subscribe(
          alpha::driver::PacketId::PacketID_POSITION,
          [this](const alpha::driver::Packet &packet) -> void
          { updatePositionCb(packet, hw_joint_struct_); });

      driver_.subscribe(
          alpha::driver::PacketId::PacketID_VELOCITY,
          [this](const alpha::driver::Packet &packet) -> void
          { updateVelocityCb(packet, hw_joint_struct_); });

      driver_.subscribe(
          alpha::driver::PacketId::PacketID_CURRENT,
          [this](const alpha::driver::Packet &packet) -> void
          { updateCurrentCb(packet, hw_joint_struct_); });

      feedback_callbacks_registered_ = true;
    }

    // Start a thread to request state updates
    running_.store(true);
    state_request_worker_ = std::thread(&ReachSystemMultiInterfaceHardware::pollState, this, cfg_.state_update_freq_);

    constexpr auto DEFAULT_TRANSFORM_TOPIC = "/tf";
    try
    {
      node_frames_interface_ = std::make_shared<rclcpp::Node>(system_name + "_topics_interface");
      active_model_endpoint_.start(node_frames_interface_,robot_prefix,true,true,false);
      executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
      executor_->add_node(node_frames_interface_);
      spin_thread_ = std::thread([this]
                                 { executor_->spin(); });

      frame_transform_publisher_ = rclcpp::create_publisher<tf>(
          node_frames_interface_, DEFAULT_TRANSFORM_TOPIC, rclcpp::SystemDefaultsQoS());

      realtime_frame_transform_publisher_ =
          std::make_shared<realtime_tools::RealtimePublisher<tf>>(frame_transform_publisher_);

      const auto current_time = node_frames_interface_->now();
      auto &msg = realtime_frame_transform_publisher_->msg_;
      msg.transforms.resize(1); // will resize per publish

      dynamics_service_ = node_frames_interface_->create_service<ros2_control_blue_reach_5::srv::SetSimDynamics>(
          "/" + robot_prefix + "set_sim_manipulator_dynamics",
          [this](
              const std::shared_ptr<ros2_control_blue_reach_5::srv::SetSimDynamics::Request> request,
              std::shared_ptr<ros2_control_blue_reach_5::srv::SetSimDynamics::Response> response)
          {
            if (!request->set_manipulator_dynamics)
            {
              response->success = false;
              response->message = "set_manipulator_dynamics must be true";
              return;
            }
            const auto &dynamics = request->manipulator;
            const auto error = validate_arm_metadata(dynamics);
            if (!error.empty()) {
              response->success = false;
              response->message = error;
              return;
            }

            payload_mass = dynamics.payload_mass;
            payload_Ixx = dynamics.payload_inertia[0];
            payload_Iyy = dynamics.payload_inertia[1];
            payload_Izz = dynamics.payload_inertia[2];
            gravity_ = std::hypot(
                dynamics.gravity_vector[0], dynamics.gravity_vector[1], dynamics.gravity_vector[2]);

            RCLCPP_INFO(
                rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
                "[%s] updated hardware dynamics gravity=%.6f mass=%.3f ixx=%.6f iyy=%.6f izz=%.6f",
                robot_prefix.c_str(), gravity_, payload_mass, payload_Ixx, payload_Iyy, payload_Izz);
            response->success = true;
            response->message = "updated hardware dynamics";
          });
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(rclcpp::get_logger("SimReachSystemMultiInterfaceHardware"),
                   "Failed TF publisher setup, %s", e.what());
      stop_background_work();
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO( // NOLINT
        rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Successfully configured the ReachSystemMultiInterfaceHardware system interface for serial communication!");

    // Initialize one EKF per joint
    const std::size_t nj = get_hardware_info().joints.size();
    measurement_cursors_.assign(nj, JointMeasurementCursor{});
    x_est_list_.resize(nj);
    P_est_list_.resize(nj);
    Q_list_.resize(nj);
    R_list_.resize(nj);
    P_diag_list_.resize(nj);

    for (std::size_t i = 0; i < nj; ++i)
    {
      // state [pos, vel, acc]^T
      x_est_list_[i] = casadi::DM::zeros(3, 1);

      // covariance init
      casadi::DM P = casadi::DM::eye(3) * 0.001;
      P_est_list_[i] = P;

      // process noise
      casadi::DM Q_vec = casadi::DM::zeros(3, 1);
      Q_vec(0) = 0.001; // pos
      Q_vec(1) = 0.001; // vel
      Q_vec(2) = 0.001; // acc
      Q_list_[i] = casadi::DM::diag(Q_vec);

      // measurement noise for [pos, vel]
      casadi::DM R_vec = casadi::DM::zeros(2, 1);
      R_vec(0) = 0.01;  // position variance
      R_vec(1) = 0.005; // velocity variance
      R_list_[i] = casadi::DM::diag(R_vec);

      P_diag_list_[i] = {double(P(0, 0)), double(P(1, 1)), double(P(2, 2))};
    }

    RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
                "Initialized %zu per joint EKFs.", nj);
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_cleanup(const rclcpp_lifecycle::State &)
  {
    RCLCPP_INFO( // NOLINT
        rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "Shutting down the AlphaHardware system interface.");

    stop_background_work();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_error(
      const rclcpp_lifecycle::State &)
  {
    stop_background_work();
    // Successful cleanup permits explicit reconfiguration; it never resumes motion.
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_shutdown(
      const rclcpp_lifecycle::State &)
  {
    stop_background_work();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface>
  ReachSystemMultiInterfaceHardware::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (std::size_t i = 0; i < get_hardware_info().joints.size(); i++)
    {
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_POSITION, &hw_joint_struct_[i].current_state_.position));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_FILTERED_POSITION, &hw_joint_struct_[i].current_state_.filtered_position));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_joint_struct_[i].current_state_.velocity));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_FILTERED_VELOCITY, &hw_joint_struct_[i].current_state_.filtered_velocity));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_ACCELERATION, &hw_joint_struct_[i].current_state_.acceleration));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_ESTIMATED_ACCELERATION, &hw_joint_struct_[i].current_state_.estimated_acceleration));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_CURRENT, &hw_joint_struct_[i].current_state_.current));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_joint_struct_[i].current_state_.effort));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_COMPUTED_EFFORT, &hw_joint_struct_[i].current_state_.computed_effort));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_COMPUTED_EFFORT_UNCERTAINTY, &hw_joint_struct_[i].current_state_.computed_effort_uncertainty));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_PREDICTED_POSITION, &hw_joint_struct_[i].current_state_.predicted_position));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_PREDICTED_POSITION_UNCERTAINTY, &hw_joint_struct_[i].current_state_.predicted_position_uncertainty));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_PREDICTED_VELOCITY, &hw_joint_struct_[i].current_state_.predicted_velocity));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_PREDICTED_VELOCITY_UNCERTAINTY, &hw_joint_struct_[i].current_state_.predicted_velocity_uncertainty));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_ADAPTIVE_PREDICTED_POSITION, &hw_joint_struct_[i].current_state_.adaptive_predicted_position));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_ADAPTIVE_PREDICTED_POSITION_UNCERTAINTY, &hw_joint_struct_[i].current_state_.adaptive_predicted_position_uncertainty));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_ADAPTIVE_PREDICTED_VELOCITY, &hw_joint_struct_[i].current_state_.adaptive_predicted_velocity));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_ADAPTIVE_PREDICTED_VELOCITY_UNCERTAINTY, &hw_joint_struct_[i].current_state_.adaptive_predicted_velocity_uncertainty));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_STATE_ID, &hw_joint_struct_[i].current_state_.state_id));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_SIM_TIME, &hw_joint_struct_[i].current_state_.sim_time));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_SIM_PERIOD, &hw_joint_struct_[i].current_state_.sim_period));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, get_hardware_info().joints[i].state_interfaces[21].name, &hw_joint_struct_[i].current_state_.gravityF_x));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, get_hardware_info().joints[i].state_interfaces[22].name, &hw_joint_struct_[i].current_state_.gravityF_y));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, get_hardware_info().joints[i].state_interfaces[23].name, &hw_joint_struct_[i].current_state_.gravityF_z));

      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, get_hardware_info().joints[i].state_interfaces[24].name, &hw_joint_struct_[i].current_state_.gravityT_x));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, get_hardware_info().joints[i].state_interfaces[25].name, &hw_joint_struct_[i].current_state_.gravityT_y));
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          get_hardware_info().joints[i].name, get_hardware_info().joints[i].state_interfaces[26].name, &hw_joint_struct_[i].current_state_.gravityT_z));
    };

    // 0-3: payload
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[0].name, &payload_mass));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[1].name, &payload_Ixx));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[2].name, &payload_Iyy));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[3].name, &payload_Izz));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[4].name, &gravity_));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[5].name, &control_power_));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
        get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[6].name, &control_energy_));
    const auto add = [&](const std::string &name, double *value) {
      state_interfaces.emplace_back(get_hardware_info().gpios[0].name, name, value);
    };
    auto id = [&](const std::string &name, double &v) { add("identification."+name, &v); };
    id("time", identification_snapshot_.time);
    id("supported", identification_snapshot_.supported);
    for(int j=0;j<5;++j) {
      id("position."+std::to_string(j), identification_snapshot_.position[j]);
      id("velocity."+std::to_string(j), identification_snapshot_.velocity[j]);
      id("impulse."+std::to_string(j), identification_snapshot_.impulse[j]);
      id("generation."+std::to_string(j), identification_snapshot_.generation[j]);
      id("valid."+std::to_string(j), identification_snapshot_.valid[j]);
    }
    for(int j=0;j<15;++j) id("context."+std::to_string(j), identification_snapshot_.context[j]);
    // Legacy names retained for layout compatibility; on hardware these count
    // accepted serial snapshots and estimator lifecycle generations, not sim ticks.
    add("sim_step", &arm_observer_.sample_step);
    add("sim_generation", &arm_observer_.generation);
    add("estimator_step", &arm_observer_.step);
    disturbance_metadata_.export_interfaces(get_hardware_info().gpios[0].name, state_interfaces);
    add("estimator_valid", &arm_observer_.valid);
    const std::array<std::string,4> axes{"e","d","c","b"};
    for(int i=0;i<4;++i) {
      add("estimated_disturbance.torque."+axes[i], &arm_observer_.torque[i]);
      add("estimated_disturbance.variance.torque."+axes[i], &arm_observer_.variance[i]);
      add("estimator_joint_locked."+axes[i], &arm_observer_.locked[i]);
      add("estimator_joint_at_limit."+axes[i], &arm_observer_.at_limit[i]);
      add("estimator_disturbance_observable."+axes[i], &arm_observer_.admitted[i]);
    }
    for(int i=0;i<4;++i) for(int j=0;j<4;++j)
      add("estimated_disturbance.covariance."+std::to_string(i)+"."+std::to_string(j),
          &arm_observer_.covariance[4*i+j]);
    for(int i=0;i<81;++i)
      add("estimator_nominal_parameter."+std::to_string(i), &arm_observer_.model[i]);
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface>
  ReachSystemMultiInterfaceHardware::export_command_interfaces()
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (std::size_t i = 0; i < get_hardware_info().joints.size(); i++)
    {
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_POSITION, &hw_joint_struct_[i].command_state_.position));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_joint_struct_[i].command_state_.velocity));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_ACCELERATION, &hw_joint_struct_[i].command_state_.acceleration));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_CURRENT, &hw_joint_struct_[i].command_state_.current));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          get_hardware_info().joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_joint_struct_[i].command_state_.effort));
      command_interfaces.emplace_back(hardware_interface::CommandInterface(
          get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_COMPUTED_EFFORT, &hw_joint_struct_[i].command_state_.computed_effort));
    }

    return command_interfaces;
  }

  hardware_interface::return_type ReachSystemMultiInterfaceHardware::prepare_command_mode_switch(
      const std::vector<std::string> &start_interfaces,
      const std::vector<std::string> &stop_interfaces)
  {
    try
    {
      plan_command_switch(joint_names_, claimed_modes_, start_interfaces, stop_interfaces);
    }
    catch (const std::invalid_argument &error)
    {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "%s", error.what());
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type ReachSystemMultiInterfaceHardware::perform_command_mode_switch(
      const std::vector<std::string> &start_interfaces,
      const std::vector<std::string> &stop_interfaces)
  {
    try
    {
      const auto next = plan_command_switch(joint_names_, claimed_modes_, start_interfaces, stop_interfaces);
      ModeTransition transition;
      bool changed = false;
      for (std::size_t i = 0; i < next.size(); ++i)
      {
        const bool restarted = std::find(stop_interfaces.begin(), stop_interfaces.end(),
          joint_names_[i] + "/" + claimed_modes_[i]) != stop_interfaces.end();
        if (next[i] == claimed_modes_[i] && !restarted) continue;
        changed = true;
        const auto device = static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id);
        transition.changed[i] = true;
        transition.devices[i] = device;
        hw_joint_struct_[i].command_state_.effort = 0.0;
        hw_joint_struct_[i].command_state_.current = 0.0;
        control_level_[i] = next[i] == "effort" ? mode_level_t::MODE_EFFORT :
          next[i] == "current" ? mode_level_t::MODE_CURRENT : mode_level_t::MODE_DISABLE;
        RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
          "%s command interface: %s", joint_names_[i].c_str(), next[i].empty() ? "disabled" : next[i].c_str());
      }
      claimed_modes_ = next;
      if (changed) {
        // The manager's switch callback never waits for transport dispatch.
        // Supersede any in-flight batch; the worker zeros changed joints before
        // allowing output from the newly claimed command generation.
        std::lock_guard<std::mutex> mailbox(mailbox_mutex_);
        transition.generation = output_generation_.fetch_add(1) + 1;
        mode_transition_pending_.store(true);
        pending_output_.reset();
        if (pending_transition_) {
          for (std::size_t i = 0; i < transition.changed.size(); ++i)
            if (pending_transition_->changed[i]) {
              transition.changed[i] = true;
              transition.devices[i] = pending_transition_->devices[i];
            }
        }
        pending_transition_ = transition;
        serial_budget_.reset();
      }
    }
    catch (const std::exception &error)
    {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "Command switch failed: %s", error.what());
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_activate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    if (driver_.write_failed() || driver_.read_failed() ||
        disable_requested_.load() || !disable_completed_.load()) {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Reach activation requires a healthy connection and completed disable transition");
      return hardware_interface::CallbackReturn::FAILURE;
    }
    if (command_fault_) {
      const std::lock_guard<std::mutex> lock(access_async_states_);
      const auto now = JointFeedbackClock::Clock::now();
      for (const auto &clock : feedback_clocks_) {
        if (!clock.fresh(now)) {
          RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "Reach activation rejected: all joint feedback must be fresh");
          return hardware_interface::CallbackReturn::FAILURE;
        }
      }
    }
    arm_observer_worker_.reset();
    arm_observer_.reset();
    if(!active_arm_model_.empty()){arm_observer_.parameters=casadi::DM(active_arm_model_);std::copy(active_arm_model_.begin(),active_arm_model_.end(),arm_observer_.model.begin());}
    disturbance_metadata_.reset();
    { std::lock_guard<std::mutex> lock(access_async_states_); identification_.reset(); }
    serial_budget_.reset();
    command_fault_ = false;
    feedback_dropout_ = false;
    RCLCPP_INFO(
        rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "Activating... please wait...");
    try
    {
      std::lock_guard<std::mutex> dispatch(dispatch_mutex_);
      clear_pending_output();
      inhibit_motion_.store(false);
      driver_.setMode(alpha::driver::Mode::MODE_STANDBY, alpha::driver::DeviceId::kAllJoints);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), e.what()); // NOLINT
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (disturbance_estimator_enabled_)
      arm_observer_worker_ = std::make_unique<HardwareArmObserverWorker>(arm_observer_);
    RCLCPP_INFO(
        rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "System successfully activated!");
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn ReachSystemMultiInterfaceHardware::on_deactivate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    // The manager can call this from its realtime write cycle. The transport
    // worker owns the disable packet; leave polling and state estimation alive.
    inhibit_motion_.store(true);
    disable_completed_.store(false);
    disable_requested_.store(true);
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type ReachSystemMultiInterfaceHardware::read(
      const rclcpp::Time &time, const rclcpp::Duration &period)
  {
    active_model_endpoint_.apply_pending([this](const msg::ActiveModel &m){apply_active_model(m);});
    delta_seconds = period.seconds();
    time_seconds = time.seconds();
    // Get access to the real-time states
    std::unique_lock<std::mutex> lock(access_async_states_);
    control_power_ = 0.0;
    for (std::size_t i = 0; i < get_hardware_info().joints.size(); i++)
    {
      hw_joint_struct_[i].current_state_.position = hw_joint_struct_[i].async_state_.position;
      hw_joint_struct_[i].current_state_.velocity = hw_joint_struct_[i].async_state_.velocity;
      hw_joint_struct_[i].current_state_.current = hw_joint_struct_[i].async_state_.current;
      std::vector<DM> T2C_arg;  // legacy scalar-gripper conversion
      const auto &actuator = hw_joint_struct_[i].actuator_Properties_;
      if (i < 4) {
        const double current = hw_joint_struct_[i].current_state_.current;
        hw_joint_struct_[i].current_state_.effort = arm_actuator_model::current_to_motor_torque(actuator.kt, current);
      }
      else if (std::abs(hw_joint_struct_[i].current_state_.current) <= kTorqueCurrentZeroEpsilon)
      {
        hw_joint_struct_[i].current_state_.effort = 0.0;
      }
      else if (hw_joint_struct_[i].current_state_.current > 0)
      {
        T2C_arg = {DM(hw_joint_struct_[i].actuator_Properties_.kt),
                   DM(hw_joint_struct_[i].actuator_Properties_.forward_I_static),
                   DM(hw_joint_struct_[i].current_state_.current)};
      }
      else
      {
        T2C_arg = {DM(hw_joint_struct_[i].actuator_Properties_.kt),
                   DM(hw_joint_struct_[i].actuator_Properties_.backward_I_static),
                   DM(hw_joint_struct_[i].current_state_.current)};
      };
      if (i >= 4 && std::abs(hw_joint_struct_[i].current_state_.current) > kTorqueCurrentZeroEpsilon)
      {
        std::vector<DM> torque = utils_service.current2torqueMap(T2C_arg);
        hw_joint_struct_[i].current_state_.effort = torque.at(0).scalar();
      }
      hw_joint_struct_[i].current_state_.computed_effort = hw_joint_struct_[i].command_state_.effort;

      control_power_ += std::abs(hw_joint_struct_[i].current_state_.effort * hw_joint_struct_[i].current_state_.velocity);
      hw_joint_struct_[i].current_state_.sim_time = time_seconds;
      hw_joint_struct_[i].current_state_.sim_period = delta_seconds;
    };

    std::array<double,4> id_lower{}, id_upper{};
    for(int j=0;j<4;++j) {
      id_lower[j]=hw_joint_struct_[j].limits_.position_min;
      id_upper[j]=hw_joint_struct_[j].limits_.position_max;
    }
    identification_.snapshot(std::chrono::duration<double>(JointFeedbackClock::Clock::now().time_since_epoch()).count(), id_lower, id_upper);
    identification_snapshot_=identification_.sample;
    if(payload_mass!=0) identification_snapshot_.supported=0;
    std::array<JointFeedbackClock,5> filter_clocks;
    std::copy(feedback_clocks_.begin(), feedback_clocks_.end(), filter_clocks.begin());
    std::array<JointFeedbackClock,4> clocks;
    for(int i=0;i<4;++i) clocks[i]=feedback_clocks_[i];
    // Numerical estimation must not block serial receive callbacks. State and
    // timestamps above are one protected snapshot; only async_state changes there.
    lock.unlock();
    control_energy_ += control_power_ * delta_seconds;

    // Serial positions arrive at 20 Hz. FK and COM transforms depend only on
    // position and the fixed mounting constants below, not the 200 Hz tick.
    // Reuse exactly identical inputs; never quantize or defer a changed pose.
    std::array<double, 4> kinematics_position;
    for (int i=0; i<4; ++i)
      kinematics_position[i] = hw_joint_struct_[i].current_state_.position;
    if (!kinematics_valid_ || kinematics_position != kinematics_position_) {
      DM q = DM::vertcat({hw_joint_struct_[0].current_state_.position,
                          hw_joint_struct_[1].current_state_.position,
                          hw_joint_struct_[2].current_state_.position,
                          hw_joint_struct_[3].current_state_.position});

      DM base_T = DM::vertcat({0.190, 0.000, -0.120, 3.141592653589793, 0.000, 0.000});
      DM world_T = DM::vertcat({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

       DM tipOffset = DM::vertcat({0.0, 0.0, 0.04, 0.0, 0.0, 0.0});

      std::vector<DM> fk_args = {q, base_T, world_T, tipOffset};
      T_i_ = utils_service.forward_kinematics(fk_args);

      DM c_sample = DM::vertcat({5e-12, -1e-12, 16e-12,
                                 73.563e-12, -0.091e-12, -0.734e-12,
                                 17e-12, -26e-12, 2e-12,
                                 -0.030e-12, -12e-12, -98e-12});
      DM r_com_body = DM::vertcat({0.0, 0.0, 0.0});


      std::vector<DM> fkcom_args = {q, c_sample, r_com_body, base_T, world_T, tipOffset};
      T_com_i_ = utils_service.forward_kinematics_com(fkcom_args);

      kinematics_position_ = kinematics_position;
      kinematics_valid_ = true;
    }

    // Time step for this cycle
    casadi::DM dt_dm(delta_seconds);

    // Predict every read; correct each sensor field once per received packet.
    for (std::size_t i = 0; i < get_hardware_info().joints.size(); ++i)
    {
      // Pack measurement
      casadi::DM y_k = casadi::DM::zeros(2, 1);
      y_k(0) = hw_joint_struct_[i].current_state_.position;
      y_k(1) = hw_joint_struct_[i].current_state_.velocity;

      const auto fresh = measurement_cursors_[i].take(filter_clocks[i]);

      // Bundle inputs for this joint
      std::vector<casadi::DM> ekf_inputs = {
          x_est_list_[i], // x_k
          P_est_list_[i], // P_k
          dt_dm,          // dt
          y_k,            // measurement
          Q_list_[i],     // Q
          R_list_[i],     // R
          DM(std::vector<double>{fresh[0], fresh[1]})
      };

      // EKF update
      std::vector<casadi::DM> ekf_out = utils_service.manip_Exkalman_update(ekf_inputs);

      // Extract results
      x_est_list_[i] = ekf_out[0];
      P_est_list_[i] = ekf_out[1];

      // Cache diagonals
      for (std::size_t d = 0; d < 3; ++d)
      {
        P_diag_list_[i][d] = double(P_est_list_[i](d, d));
      }

      // Write filtered states back to this joint.
      const double filtered_position = dense_vector_value(x_est_list_[i], 0);
      const double filtered_velocity = dense_vector_value(x_est_list_[i], 1);
      const double estimated_acceleration = dense_vector_value(x_est_list_[i], 2);
      hw_joint_struct_[i].current_state_.filtered_position = filtered_position;
      hw_joint_struct_[i].current_state_.filtered_velocity = filtered_velocity;
      hw_joint_struct_[i].current_state_.estimated_acceleration = estimated_acceleration;
      hw_joint_struct_[i].current_state_.acceleration = estimated_acceleration;
    }
    // Controller-facing filters above stay synchronous. Only shadow diagnostics
    // consume this bounded mailbox; never wait for a serial-interval EKF here.
    if(arm_observer_worker_) {
      HardwareArmObserverWorker::Sample sample;
      sample.clocks=clocks;
      for(int i=0;i<4;++i) {
        sample.measurement[i]=hw_joint_struct_[i].current_state_.position;
        sample.measurement[4+i]=hw_joint_struct_[i].current_state_.velocity;
        sample.input[i]=hw_joint_struct_[i].current_state_.effort;
        sample.lower[i]=hw_joint_struct_[i].limits_.position_min;
        sample.upper[i]=hw_joint_struct_[i].limits_.position_max;
      }
      const auto now=JointFeedbackClock::Clock::now();
      const double previous_step=arm_observer_.step;
      arm_observer_worker_->exchange(sample,arm_observer_,now);
      if(arm_observer_.valid==1. && arm_observer_.step!=previous_step) {
        const auto age=std::chrono::duration_cast<std::chrono::nanoseconds>(now-arm_observer_.last).count();
        disturbance_metadata_.update(node_frames_interface_ ? node_frames_interface_->now().nanoseconds()-age : -1,arm_observer_.Q,8);
      }
    }
    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type ReachSystemMultiInterfaceHardware::write(
      const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    try
    {
      const auto transport_failed = [this]() {
        if (!driver_.write_failed() && !driver_.read_failed()) return false;
        if (!command_fault_)
          RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "Serial transport failed; hardware write cannot confirm command delivery.");
        command_fault_ = true;
        return true;
      };
      if (transport_failed()) {
        inhibit_motion_.store(true);
        return hardware_interface::return_type::DEACTIVATE;
      }
      if (command_fault_ || inhibit_motion_.load()) return hardware_interface::return_type::DEACTIVATE;
      if (mode_transition_pending_.load()) return hardware_interface::return_type::OK;
      const auto now = JointFeedbackClock::Clock::now();
      bool fresh = true;
      {
        const std::lock_guard<std::mutex> lock(access_async_states_);
        for (std::size_t i = 0; i < feedback_clocks_.size(); ++i)
          if (!claimed_modes_[i].empty() && !feedback_clocks_[i].fresh(now)) fresh = false;
      }
      if (!fresh) {
        // Suppress all further motion until explicit lifecycle reactivation.
        inhibit_motion_.store(true);
        feedback_dropout_ = true;
        command_fault_ = true;
        return hardware_interface::return_type::DEACTIVATE;
      }
      if (!serial_budget_.command_due(SerialBudget::Clock::now()))
      {
        return hardware_interface::return_type::OK;
      }
      OutputBatch output{};
      if (hw_joint_struct_.size() > output.size()) return hardware_interface::return_type::ERROR;
      for (std::size_t i = 0; i < hw_joint_struct_.size(); i++)
      {
        const auto &command = hw_joint_struct_[i].command_state_;
        const bool invalid_effort = control_level_[i] == mode_level_t::MODE_EFFORT && !std::isfinite(command.effort);
        const bool invalid_current = control_level_[i] == mode_level_t::MODE_CURRENT && !std::isfinite(command.current);
        if (invalid_effort || invalid_current) {
          const auto device = static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id);
          output[i] = {mode_level_t::MODE_CURRENT, device, 0.0};
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            *node_frames_interface_->get_clock(), 1000, "Non-finite command rejected for %s; zero requested", joint_names_[i].c_str());
          continue;
        }
        switch (control_level_[i])
        {
        case mode_level_t::MODE_POSITION:
          if (!std::isnan(hw_joint_struct_[i].command_state_.position))
          {
            // Get the target device
            const auto target_device = static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id);

            // Get the target position; if the command is for the jaws, then convert from m to mm
            const double target_position =
                static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id) == alpha::driver::DeviceId::kLinearJaws
                    ? hw_joint_struct_[i].command_state_.position * 1000
                    : hw_joint_struct_[i].command_state_.position;
            output[i] = {mode_level_t::MODE_POSITION, target_device, target_position};
          }
          break;
        case mode_level_t::MODE_VELOCITY:
          if (!std::isnan(hw_joint_struct_[i].command_state_.velocity))
          {
            // Get the target device
            const auto target_device = static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id);

            // Get the target velocity; if the command is for the jaws, then convert from m/s to mm/s
            const double target_velocity =
                static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id) == alpha::driver::DeviceId::kLinearJaws
                    ? hw_joint_struct_[i].command_state_.velocity * 1000
                    : hw_joint_struct_[i].command_state_.velocity;
            // RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "%d size is %f", static_cast<int>(target_device), target_velocity);

            output[i] = {mode_level_t::MODE_VELOCITY, target_device, target_velocity};
          }
          break;
        case mode_level_t::MODE_CURRENT:
          if (!std::isnan(hw_joint_struct_[i].command_state_.current))
          {
            // Get the target device
            const auto target_device = static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id);

            // enforce hard limit;
            const double enforced_target_current = hw_joint_struct_[i].enforce_hard_limits(hw_joint_struct_[i].command_state_.current);

            output[i] = {mode_level_t::MODE_CURRENT, target_device, enforced_target_current};
          }
          break;
        case mode_level_t::MODE_EFFORT:
          if (!std::isnan(hw_joint_struct_[i].command_state_.effort))
          {
            double requested_effort = hw_joint_struct_[i].command_state_.effort;
            std::vector<DM> T2C_arg;  // local: never shared with the read path
            double requested_current = 0.0;
            if (std::abs(requested_effort) <= kTorqueCurrentZeroEpsilon)
            {
              requested_current = 0.0;
            }
            else if (requested_effort > 0)
            {
              T2C_arg = {DM(hw_joint_struct_[i].actuator_Properties_.kt),
                         DM(hw_joint_struct_[i].actuator_Properties_.forward_I_static),
                         DM(requested_effort)};
            }
            else
            {
              T2C_arg = {DM(hw_joint_struct_[i].actuator_Properties_.kt),
                         DM(hw_joint_struct_[i].actuator_Properties_.backward_I_static),
                         DM(requested_effort)};
            }

            // Preserve the commissioned command map. Adding full static-current
            // offsets to every small torque caused hold drift on physical hardware;
            // the configured offsets are not a validated inverse actuator model.
            if (std::abs(requested_effort) > kTorqueCurrentZeroEpsilon)
            {
              std::vector<DM> currentMap = utils_service.torque2currentMap(T2C_arg);
              requested_current = currentMap.at(0).scalar();
            }

            // Get the target device
            const auto target_device = static_cast<alpha::driver::DeviceId>(hw_joint_struct_[i].device_id);

            // enforce hard limit;
            const double enforced_target_current = hw_joint_struct_[i].enforce_hard_limits(requested_current);
            // RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "effort mode::current from torque :::%f ", enforced_target_current);
            output[i] = {mode_level_t::MODE_CURRENT, target_device, enforced_target_current};
          }
          break;
        case mode_level_t::MODE_STANDBY:
          // Handle standby mode if needed, or just break
          break;
        case mode_level_t::MODE_DISABLE:
          // Handle disable mode if needed, or just break
          break;
        default:
          // Existing code for default case...
          break;
        }
      }
      submit_output(output);
      if (transport_failed()) {
        inhibit_motion_.store(true);
        return hardware_interface::return_type::DEACTIVATE;
      }

    }
    catch (const std::exception &error)
    {
      command_fault_ = true;
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Hardware command failed: %s", error.what());
      return hardware_interface::return_type::ERROR;
    }
    if (realtime_frame_transform_publisher_ && realtime_frame_transform_publisher_->trylock())
    {
      const auto current_time = node_frames_interface_->now();
      auto &msg = realtime_frame_transform_publisher_->msg_;
      auto &transforms = msg.transforms;

      const std::string base = robot_prefix + "base_link";
      const size_t nj = T_i_.size();
      const size_t nc = T_com_i_.size();

      transforms.clear();
      transforms.resize(nj + nc);

      // Joints
      for (size_t i = 0; i < nj; ++i)
      {
        auto &t = transforms[i];
        t.header.stamp = current_time;
        t.header.frame_id = base;
        t.child_frame_id = robot_prefix + "joint_" + std::to_string(i);

        try
        {
          const auto v_dense = dense_vector(T_i_[i], 7); // [x y z qw qx qy qz]
          t.transform.translation.x = v_dense[0];
          t.transform.translation.y = v_dense[1];
          t.transform.translation.z = v_dense[2];

          tf2::Quaternion q;
          q.setW(v_dense[3]);
          q.setX(v_dense[4]);
          q.setY(v_dense[5]);
          q.setZ(v_dense[6]);
          t.transform.rotation = tf2::toMsg(q);
        }
        catch (const std::exception &)
        {
          // fallback, zero transform on bad shape
          t.transform.translation.x = 0.0;
          t.transform.translation.y = 0.0;
          t.transform.translation.z = 0.0;
          t.transform.rotation.w = 1.0;
          t.transform.rotation.x = 0.0;
          t.transform.rotation.y = 0.0;
          t.transform.rotation.z = 0.0;
        }
      }

      // COMs
      for (size_t i = 0; i < nc; ++i)
      {
        auto &t = transforms[nj + i];
        t.header.stamp = current_time;
        t.header.frame_id = base;
        t.child_frame_id = robot_prefix + "link_com_" + std::to_string(i);

        try
        {
          const auto v_dense = dense_vector(T_com_i_[i], 7); // [x y z qw qx qy qz]
          t.transform.translation.x = v_dense[0];
          t.transform.translation.y = v_dense[1];
          t.transform.translation.z = v_dense[2];

          tf2::Quaternion q;
          q.setW(v_dense[3]);
          q.setX(v_dense[4]);
          q.setY(v_dense[5]);
          q.setZ(v_dense[6]);
          t.transform.rotation = tf2::toMsg(q);
        }
        catch (const std::exception &)
        {
          t.transform.translation.x = 0.0;
          t.transform.translation.y = 0.0;
          t.transform.translation.z = 0.0;
          t.transform.rotation.w = 1.0;
          t.transform.rotation.x = 0.0;
          t.transform.rotation.y = 0.0;
          t.transform.rotation.z = 0.0;
        }
      }

      realtime_frame_transform_publisher_->unlockAndPublish();
    }

    return hardware_interface::return_type::OK;
  }

  void ReachSystemMultiInterfaceHardware::updatePositionCb(const alpha::driver::Packet &packet, std::vector<Joint> &hw_joint_struct_ref)
  {
    if (packet.getData().size() != 4)
    {
      return;
    }

    float position;
    std::memcpy(&position, &packet.getData()[0], sizeof(position)); // NOLINT

    // Convert from mm to m if the message is from the jaws
    position = packet.getDeviceId() == alpha::driver::DeviceId::kLinearJaws ? position / 1000 : position;

    const std::lock_guard<std::mutex> lock(access_async_states_);
    // RCLCPP_INFO(
    //     rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "async position is %f", position);

    auto deviceId = static_cast<uint8_t>(packet.getDeviceId()); // Cast the device ID to uint8_t

    auto it = std::find_if(hw_joint_struct_ref.begin(), hw_joint_struct_ref.end(),
                           [deviceId](const Joint &joint)
                           { return joint.device_id == deviceId; });

    if (it != hw_joint_struct_ref.end())
    {
      if (std::isfinite(position)) it->async_state_.position = position;
      identification_.update(std::distance(hw_joint_struct_ref.begin(), it), 0,
        std::chrono::duration<double>(JointFeedbackClock::Clock::now().time_since_epoch()).count(), position);
      if (std::isfinite(position))
        feedback_clocks_[std::distance(hw_joint_struct_ref.begin(), it)].update(0, JointFeedbackClock::Clock::now());
      else feedback_clocks_[std::distance(hw_joint_struct_ref.begin(), it)].seen[0] = false;
    }
  }

  void ReachSystemMultiInterfaceHardware::updateVelocityCb(const alpha::driver::Packet &packet, std::vector<Joint> &hw_joint_struct_ref)
  {
    if (packet.getData().size() != 4)
    {
      return;
    }

    float velocity;
    std::memcpy(&velocity, &packet.getData()[0], sizeof(velocity)); // NOLINT

    // Convert from mm/s to m/s if the message is from the jaws
    velocity = packet.getDeviceId() == alpha::driver::DeviceId::kLinearJaws ? velocity / 1000 : velocity;

    const std::lock_guard<std::mutex> lock(access_async_states_);
    // RCLCPP_INFO(
    //     rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "async velocity is %f", velocity);

    auto deviceId = static_cast<uint8_t>(packet.getDeviceId()); // Cast the device ID to uint8_t

    auto it = std::find_if(hw_joint_struct_ref.begin(), hw_joint_struct_ref.end(),
                           [deviceId](const Joint &joint)
                           { return joint.device_id == deviceId; });

    if (it != hw_joint_struct_ref.end())
    {
      if (std::isfinite(velocity)) it->async_state_.velocity = velocity;
      identification_.update(std::distance(hw_joint_struct_ref.begin(), it), 1,
        std::chrono::duration<double>(JointFeedbackClock::Clock::now().time_since_epoch()).count(), velocity);
      if (std::isfinite(velocity))
        feedback_clocks_[std::distance(hw_joint_struct_ref.begin(), it)].update(1, JointFeedbackClock::Clock::now());
      else feedback_clocks_[std::distance(hw_joint_struct_ref.begin(), it)].seen[1] = false;
    }
  }

  void ReachSystemMultiInterfaceHardware::updateCurrentCb(const alpha::driver::Packet &packet, std::vector<Joint> &hw_joint_struct_ref)
  {
    if (packet.getData().size() != 4)
    {
      return;
    }

    float current;
    std::memcpy(&current, &packet.getData()[0], sizeof(current)); // NOLINT

    // Convert from mm/s to m/s if the message is from the jaws
    current = packet.getDeviceId() == alpha::driver::DeviceId::kLinearJaws ? current / 1000 : current;

    const std::lock_guard<std::mutex> lock(access_async_states_);
    // RCLCPP_INFO(
    //     rclcpp::get_logger("ReachSystemMultiInterfaceHardware"), "async current is %f", current);

    auto deviceId = static_cast<uint8_t>(packet.getDeviceId()); // Cast the device ID to uint8_t

    auto it = std::find_if(hw_joint_struct_ref.begin(), hw_joint_struct_ref.end(),
                           [deviceId](const Joint &joint)
                           { return joint.device_id == deviceId; });

    if (it != hw_joint_struct_ref.end())
    {
      if (std::isfinite(current)) it->async_state_.current = current;
      const auto index=std::distance(hw_joint_struct_ref.begin(), it);
      if(index<4) {
        // Preserve measured motor effort for identification, including at rest.
        // Friction/load rejection belongs to the model/validation, not a deadband
        // applied to the independent current measurement.
        const double torque=arm_actuator_model::current_to_motor_torque(
          it->actuator_Properties_.kt, double(current));
        identification_.update(index,2,
          std::chrono::duration<double>(JointFeedbackClock::Clock::now().time_since_epoch()).count(),torque);
      }

      if (std::isfinite(current))
        feedback_clocks_[std::distance(hw_joint_struct_ref.begin(), it)].update(2, JointFeedbackClock::Clock::now());
      else feedback_clocks_[std::distance(hw_joint_struct_ref.begin(), it)].seen[2] = false;
    }
  }

  void ReachSystemMultiInterfaceHardware::submit_output(const OutputBatch &output)
  {
    std::lock_guard<std::mutex> lock(mailbox_mutex_);
    if (mode_transition_pending_.load() || inhibit_motion_.load()) return;
    pending_output_ = PendingOutput{output, output_generation_.load()};
    output_stamp_ = SerialBudget::Clock::now();
  }

  void ReachSystemMultiInterfaceHardware::clear_pending_output()
  {
    std::lock_guard<std::mutex> lock(mailbox_mutex_);
    pending_output_.reset();
    pending_transition_.reset();
    mode_transition_pending_.store(false);
    output_generation_.fetch_add(1);
  }

  void ReachSystemMultiInterfaceHardware::send_pending_output()
  {
    std::lock_guard<std::mutex> dispatch(dispatch_mutex_);
    std::optional<PendingOutput> batch;
    {
      std::lock_guard<std::mutex> lock(mailbox_mutex_);
      if (SerialBudget::Clock::now() - output_stamp_ > std::chrono::milliseconds(50))
        pending_output_.reset();
      batch.swap(pending_output_);
    }
    if (!batch) return;
    for (const auto &joint : batch->joints) {
      if (batch->generation != output_generation_.load() || mode_transition_pending_.load()) return;
      if (!running_.load() || inhibit_motion_.load() || driver_.write_failed() || driver_.read_failed()) return;
      switch (joint.mode) {
        case mode_level_t::MODE_CURRENT:
          driver_.setCurrent(joint.value, joint.device);
          if (joint.value == 0.) driver_.setVelocity(0., joint.device);
          break;
        case mode_level_t::MODE_POSITION: driver_.setPosition(joint.value, joint.device); break;
        case mode_level_t::MODE_VELOCITY: driver_.setVelocity(joint.value, joint.device); break;
        default: break;
      }
    }
  }

  void ReachSystemMultiInterfaceHardware::send_pending_transition()
  {
    std::lock_guard<std::mutex> dispatch(dispatch_mutex_);
    std::optional<ModeTransition> transition;
    {
      std::lock_guard<std::mutex> mailbox(mailbox_mutex_);
      transition.swap(pending_transition_);
    }
    if (!transition || inhibit_motion_.load()) return;
    for (std::size_t i = 0; i < transition->changed.size(); ++i) {
      if (!running_.load() || inhibit_motion_.load()) return;
      if (!transition->changed[i]) continue;
      driver_.setCurrent(0.0, transition->devices[i]);
      driver_.setVelocity(0.0, transition->devices[i]);
    }
    std::lock_guard<std::mutex> mailbox(mailbox_mutex_);
    if (transition->generation == output_generation_.load())
      mode_transition_pending_.store(false);
  }

  void ReachSystemMultiInterfaceHardware::send_requested_disable()
  {
    if (!disable_requested_.exchange(false)) return;
    std::lock_guard<std::mutex> dispatch(dispatch_mutex_);
    clear_pending_output();
    driver_.setMode(alpha::driver::Mode::MODE_DISABLE, alpha::driver::DeviceId::kAllJoints);
    if (feedback_dropout_) {
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Reach feedback stale or invalid; motion inhibited; explicit reactivation required. %s",
        driver_.serial_diagnostics().c_str());
    }
    RCLCPP_INFO(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
      "Reach motion inhibited; disable packet written; feedback polling continues");
    disable_completed_.store(true);
  }

  void ReachSystemMultiInterfaceHardware::pollState(int freq)
  {
    using namespace alpha::driver;
    const std::chrono::duration<double> period(1. / std::max(1, freq));
    auto last_poll = SerialBudget::Clock::now() - std::chrono::seconds(1);
    bool last_batch_was_poll = false;
    try {
      while (running_.load()) {
        send_requested_disable();
        send_pending_transition();
        const auto now = SerialBudget::Clock::now();
        if (driver_.ready_for_periodic_batch()) {
          bool fresh_output = false;
          {
            std::lock_guard<std::mutex> mailbox(mailbox_mutex_);
            fresh_output = pending_output_.has_value() &&
              now - output_stamp_ <= std::chrono::milliseconds(50) &&
              !mode_transition_pending_.load() && !inhibit_motion_.load();
          }
          // Under delayed transport every admitted slot may already be past
          // the next poll deadline. Alternate overdue polls with fresh queued
          // output so neither stream can monopolize those scarce slots.
          if (now - last_poll >= period && !(last_batch_was_poll && fresh_output)) {
            last_poll = now;
            for (auto field : {PacketId::PacketID_VELOCITY, PacketId::PacketID_POSITION,
                               PacketId::PacketID_CURRENT}) {
              for (unsigned id = 1; id <= 5 && running_.load(); ++id)
                driver_.request(field, static_cast<DeviceId>(id));
            }
            last_batch_was_poll = true;
          } else if (fresh_output) {
            send_pending_output();
            last_batch_was_poll = false;
          }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    } catch (const std::exception &error) {
      inhibit_motion_.store(true);
      RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
        "Reach transport worker stopped: %s", error.what());
    }
  }

  void ReachSystemMultiInterfaceHardware::stop_background_work() noexcept
  {
    arm_observer_worker_.reset();
    running_.store(false);

    if (state_request_worker_.joinable())
    {
      state_request_worker_.join();
    }

    if (driver_started_)
    {
      // Error/shutdown transitions need not pass through on_deactivate.
      // Attempt disable while the port is still open, but always close/join
      // even if the transport is already unavailable.
      try
      {
        driver_.setMode(alpha::driver::Mode::MODE_DISABLE, alpha::driver::DeviceId::kAllJoints);
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
          "Could not send disable during Reach cleanup: %s", e.what());
      }
      if (feedback_dropout_) {
        RCLCPP_ERROR(rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
          "Claimed-joint feedback stale or invalid. Motion inhibited. %s",
          driver_.serial_diagnostics().c_str());
      }
      try
      {
        driver_.stop();
      }
      catch (const std::exception &e)
      {
        RCLCPP_WARN(
            rclcpp::get_logger("ReachSystemMultiInterfaceHardware"),
            "Exception while stopping Reach serial driver: %s", e.what());
      }
      driver_started_ = false;
    }

    // No RX callback or polling worker can access these after driver.stop().
    for (auto &clock : feedback_clocks_) clock = JointFeedbackClock{};
    for (auto &mode : claimed_modes_) mode.clear();
    for (auto &level : control_level_) level = mode_level_t::MODE_STANDBY;
    for (auto &joint : hw_joint_struct_)
    {
      joint.command_state_.effort = 0.;
      joint.command_state_.current = 0.;
      joint.command_state_.velocity = 0.;
      joint.command_state_.acceleration = 0.;
      joint.command_state_.computed_effort = 0.;
    }

    if (executor_)
    {
      executor_->cancel();
    }
    if (spin_thread_.joinable())
    {
      spin_thread_.join();
    }
    executor_.reset();
    active_model_endpoint_.stop();
    node_frames_interface_.reset();
  }


  void ReachSystemMultiInterfaceHardware::apply_active_model(const msg::ActiveModel &model)
  {
    active_arm_model_.assign(model.arm_parameters.begin(),model.arm_parameters.end());
    arm_observer_.parameters=casadi::DM(active_arm_model_);
    std::copy(active_arm_model_.begin(),active_arm_model_.end(),arm_observer_.model.begin());
    // Kinematic feedback and calibrated current-to-torque conversion are unchanged.
  }
} // namespace ros2_control_blue_reach_5

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
    ros2_control_blue_reach_5::ReachSystemMultiInterfaceHardware,
    hardware_interface::SystemInterface)
