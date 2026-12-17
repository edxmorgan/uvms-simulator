#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"
#include "ros2_control_blue_reach_5/calibration_admission.hpp"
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

#include "ros2_control_blue_reach_5/bluerov_system_multi_interface.hpp"
#include "ros2_control_blue_reach_5/kinematic_vehicle_filter.hpp"

#include "ros2_control_blue_reach_5/dvldriver.hpp"
#include <angles/angles.h>
#include <Eigen/Cholesky>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include <cstring>
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include <random>
#include <rclcpp/qos.hpp>
#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"

using namespace casadi;

namespace ros2_control_blue_reach_5
{
    namespace
    {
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

        template <typename Map>
        bool bool_param(const Map &params, const std::string &name, const bool default_value)
        {
            const auto it = params.find(name);
            if (it == params.cend())
            {
                return default_value;
            }
            return it->second == "true" || it->second == "True" || it->second == "1";
        }

        double camera_mount_pwm_to_pitch(const double pwm)
        {
            constexpr double kMinPwm = 1100.0;
            constexpr double kNeutralPwm = 1500.0;
            constexpr double kMaxPwm = 1900.0;
            constexpr double kMaxPitchRad = 0.7853981633974483;
            const double clamped_pwm = std::clamp(pwm, kMinPwm, kMaxPwm);
            if (clamped_pwm >= kNeutralPwm)
            {
                return (clamped_pwm - kNeutralPwm) / (kMaxPwm - kNeutralPwm) * kMaxPitchRad;
            }
            return (clamped_pwm - kNeutralPwm) / (kNeutralPwm - kMinPwm) * kMaxPitchRad;
        }

        template <typename Map>
        std::string string_param(const Map &params, const std::string &name, const std::string &default_value)
        {
            const auto it = params.find(name);
            return it == params.cend() ? default_value : it->second;
        }

        template <typename Map>
        int int_param(const Map &params, const std::string &name, const int default_value)
        {
            const auto it = params.find(name);
            if (it == params.cend())
            {
                return default_value;
            }
            return std::stoi(it->second);
        }
    } // namespace

    hardware_interface::CallbackReturn BlueRovSystemMultiInterfaceHardware::on_init(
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
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "System name: %s", system_name.c_str());

        // Print the CasADi version
        std::string casadi_version = CasadiMeta::version();
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "CasADi computer from vehicle system: %s", casadi_version.c_str());

        // Use CasADi's "external" to load the compiled functions
        utils_service.genForces2propThrust = utils_service.load_casadi_fun("F_thrusters", "libF_thrust.so");
        utils_service.from_thrust_to_pwm = utils_service.load_casadi_fun("getNpwm", "libThrust_PWM.so");
        const auto selection = get_hardware_info().hardware_parameters.find("state_estimator");
        const std::string estimator = selection == get_hardware_info().hardware_parameters.end()
            ? "kinematic_kalman" : selection->second;
        if (estimator != "kinematic_kalman" && estimator != "disturbance_ekf") {
            RCLCPP_ERROR(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                "Unknown state_estimator: %s", estimator.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        calibrated_estimator_parameters_.clear();
        use_disturbance_ekf_ = estimator == "disturbance_ekf";
        if(use_disturbance_ekf_) {
            try { calibrated_estimator_parameters_=uvms::calibration::vehicle(get_hardware_info().hardware_parameters); }
            catch(const std::exception &error) {
                RCLCPP_ERROR(rclcpp::get_logger("VehicleCalibration"),"%s",error.what());
                return hardware_interface::CallbackReturn::ERROR;
            }
        }

            utils_service.uv_Exkalman_update = utils_service.load_casadi_fun("disturbance_ekf_update", "libdisturbanceEKF_next.so");
            estimator_predict_ = utils_service.load_casadi_fun("disturbance_ekf_predict", "libdisturbanceEKF_next.so");
            estimator_covariance_predict_ = utils_service.load_casadi_fun("disturbance_ekf_predict_covariance", "libdisturbanceEKF_next.so");
            estimator_correct_ = utils_service.load_casadi_fun("disturbance_ekf_correct", "libdisturbanceEKF_next.so");
            sensor_correct_ = utils_service.load_casadi_fun("disturbance_ekf_sensor_correct", "libdisturbanceEKF_next.so");
            sensor_model_ = utils_service.load_casadi_fun("vehicle_sensor_model", "libdisturbanceEKF_next.so");
            estimator_nominal_parameters_ = casadi::DM(calibrated_estimator_parameters_.empty() ? default_nominal_vehicle_parameters() : calibrated_estimator_parameters_);
            const auto estimator_model = calibrated_estimator_parameters_.empty() ? default_nominal_vehicle_parameters() : calibrated_estimator_parameters_;
            std::copy(estimator_model.begin(), estimator_model.end(), estimator_model_readback_.begin());
            kinematic_update_ = make_kinematic_vehicle_filter();
            kinematic_gyro_correct_ = make_kinematic_gyro_correction();
        utils_service.pwm_to_thrusts = utils_service.load_casadi_fun("pwm_to_thrusts", "libPWM_THRUST.so");
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
            "Vehicle state estimator: %s%s", estimator.c_str(),
            use_disturbance_ekf_ ? " (experimental, explicitly enabled)" : " (previous kinematic filter)");
        utils_service.pwm2rads = utils_service.load_casadi_fun("pwm_to_rads", "libPWM_RAD.so");
        utils_service.unwrap = utils_service.load_casadi_fun("unwrap", "libAngWrap.so");

        if (get_hardware_info().hardware_parameters.find("world_frame_id") == get_hardware_info().hardware_parameters.cend())
        {
            RCLCPP_ERROR( // NOLINT
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "The 'world_frame_id' parameter is required.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        hw_vehicle_struct.world_frame_id = get_hardware_info().hardware_parameters.at("world_frame_id");

        if (get_hardware_info().hardware_parameters.find("body_frame_id") == get_hardware_info().hardware_parameters.cend())
        {
            RCLCPP_ERROR( // NOLINT
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "The 'body_frame_id' parameter is required.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        hw_vehicle_struct.body_frame_id = get_hardware_info().hardware_parameters.at("body_frame_id");

        if (get_hardware_info().hardware_parameters.find("map_frame_id") == get_hardware_info().hardware_parameters.cend())
        {
            RCLCPP_ERROR( // NOLINT
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "The 'map_frame_id' parameter is required.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        hw_vehicle_struct.map_frame_id = get_hardware_info().hardware_parameters.at("map_frame_id");

        if (get_hardware_info().hardware_parameters.find("prefix") == get_hardware_info().hardware_parameters.cend())
        {
            RCLCPP_ERROR( // NOLINT
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "The 'prefix' parameter is required.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        hw_vehicle_struct.robot_prefix = get_hardware_info().hardware_parameters.at("prefix");

        if (get_hardware_info().hardware_parameters.find("use_pwm") == get_hardware_info().hardware_parameters.cend())
        {
            RCLCPP_ERROR( // NOLINT
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "The 'use_pwm' parameter is required.");
            return hardware_interface::CallbackReturn::ERROR;
        }
        const std::string use_pwm_str = get_hardware_info().hardware_parameters.at("use_pwm"); // e.g., "true", "false", "1", "0"
        hw_vehicle_struct.use_pwm =
            use_pwm_str == "true" || use_pwm_str == "True" || use_pwm_str == "1";
        use_dvl_ = bool_param(get_hardware_info().hardware_parameters, "use_dvl", false);
        manual_control_ = bool_param(get_hardware_info().hardware_parameters, "manual_control", false);
        // Dropout limits, not measurement-update periods; actual telemetry rates
        // depend on firmware and the MAVLink stream configuration.
        const auto timeout = [&](const char *name, double &value) {
            const auto &params = get_hardware_info().hardware_parameters;
            const auto it = params.find(name);
            if (it != params.end()) value = std::stod(it->second);
            if (!std::isfinite(value) || value <= 0.0)
                throw std::invalid_argument(std::string(name) + " must be finite and positive");
        };
        try {
            timeout("imu_timeout_s", imu_timeout_s_);
            timeout("pressure_timeout_s", pressure_timeout_s_);
            timeout("dvl_timeout_s", dvl_timeout_s_);
        } catch (const std::exception &error) {
            RCLCPP_ERROR(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "%s", error.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        dvl_host_ = string_param(get_hardware_info().hardware_parameters, "dvl_host", dvl_host_);
        dvl_port_ = int_param(get_hardware_info().hardware_parameters, "dvl_port", dvl_port_);

        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "robot prefix: %s", hw_vehicle_struct.robot_prefix.c_str());
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "frame id: %s", hw_vehicle_struct.world_frame_id.c_str());
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "child frame id: %s", hw_vehicle_struct.body_frame_id.c_str());
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "map frame id: %s", hw_vehicle_struct.map_frame_id.c_str());
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "use_pwm: %s", use_pwm_str.c_str());
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "use_dvl: %s", use_dvl_ ? "true" : "false");
        // map_position_x = 5.0;
        // map_position_y = 5.0;
        // map_position_z = 0.0;

        map_position_x = 0.0;
        map_position_y = 0.0;
        map_position_z = 0.0;

        map_orientaion_w = 1.0;
        map_orientaion_x = 0.0;
        map_orientaion_y = 0.0;
        map_orientaion_z = 0.0;

        blue::dynamics::Vehicle::Pose_vel initial_state{
            0.0, 0.0, 0.0, // map_frame at position: x, y, z
            0.0, 0.0, 0.0,
            1.0, 0.0, 0.0, 0.0, // Orientation: qw, qx, qy, qz
            0.0, 0.0, 0.0,      // Linear velocities: vx, vy, vz
            0.0, 0.0, 0.0,      // Angular velocities: wx, wy, wz
            0.0, 0.0, 0.0,      // Forces: Fx, Fy, Fz
            0.0, 0.0, 0.0       // Torques: Tx, Ty, Tz
        };

        hw_vehicle_struct.set_vehicle_name("blue ROV heavy 0", initial_state);

        if (get_hardware_info().joints.size() != 9 ||
            get_hardware_info().joints.back().name != hw_vehicle_struct.robot_prefix + "camera_mount_joint") {
            RCLCPP_ERROR(rclcpp::get_logger("VehicleHardware"), "Expected eight thrusters followed by the camera mount joint");
            return hardware_interface::CallbackReturn::ERROR;
        }
        try {
            sensor_mounts_ = VehicleSensorMounts::from_urdf(
                get_hardware_info().original_xml, hw_vehicle_struct.robot_prefix);
            sensor_offsets_ = casadi::DM(std::vector<double>(
                sensor_mounts_.offsets.begin(), sensor_mounts_.offsets.end()));
        } catch (const std::exception &e) {
            RCLCPP_ERROR(rclcpp::get_logger("VehicleHardware"), "%s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        hw_vehicle_struct.thrustSizeAllocation(get_hardware_info().joints.size() - 1);

        for (const hardware_interface::ComponentInfo &joint : get_hardware_info().joints)
        {
            if (joint.name == hw_vehicle_struct.robot_prefix + "camera_mount_joint") {
                if (joint.state_interfaces.size() != 1 ||
                    joint.state_interfaces.front().name != "position" || !joint.command_interfaces.empty())
                    return hardware_interface::CallbackReturn::ERROR;
                continue;
            }
            // Make sure the the joint-level parameters exist
            if (
                joint.parameters.find("param_name") == joint.parameters.cend() ||
                joint.parameters.find("default_param_value") == joint.parameters.cend() ||
                joint.parameters.find("channel") == joint.parameters.cend() ||
                joint.parameters.find("neutral_pwm") == joint.parameters.cend() ||
                joint.parameters.find("direction") == joint.parameters.cend())
            {
                RCLCPP_ERROR( // NOLINT
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "Joint %s missing required configurations. Ensure that the `param_name`, `default_param_value`, `neutral_pwm` "
                    "`channel` and `direction` are provided for each joint.",
                    joint.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            };

            rcl_interfaces::msg::Parameter mavros_rc_param;
            mavros_rc_param.name = joint.parameters.at("param_name");
            mavros_rc_param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
            mavros_rc_param.value.integer_value = std::stoi(joint.parameters.at("default_param_value"));

            int rc_channel = std::stoi(joint.parameters.at("channel"));
            int rc_neutral_pwm = std::stoi(joint.parameters.at("neutral_pwm"));
            int rc_direction = std::stoi(joint.parameters.at("direction"));

            Thruster::State defaultState{};
            hw_vehicle_struct.hw_thrust_structs_.emplace_back(joint.name, mavros_rc_param, rc_channel, rc_neutral_pwm, rc_direction, defaultState);
            // RRBotSystemMultiInterface has exactly 6 joint state interfaces
            if (joint.state_interfaces.size() != 6)
            {
                RCLCPP_FATAL(
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "Thruster '%s'has %zu state interfaces. 6 expected.", joint.name.c_str(),
                    joint.state_interfaces.size());
                return hardware_interface::CallbackReturn::ERROR;
            };

            if (joint.command_interfaces.size() != 1)
            {
                RCLCPP_FATAL(
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "Thruster '%s'has %zu command interfaces. 1 expected.", joint.name.c_str(),
                    joint.command_interfaces.size());
                return hardware_interface::CallbackReturn::ERROR;
            };
        };
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "hw_vehicle_struct size: %zu",
                    hw_vehicle_struct.hw_thrust_structs_.size());

        for (const hardware_interface::ComponentInfo &gpio : get_hardware_info().gpios)
        {
            // Make sure the the gpio-level parameters exist
            if (
                gpio.parameters.find("Light1_channel") == gpio.parameters.cend() ||
                gpio.parameters.find("Light2_channel") == gpio.parameters.cend() ||
                gpio.parameters.find("CameraMountPitch_channel") == gpio.parameters.cend())
            {
                RCLCPP_ERROR( // NOLINT
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "GPIO %s missing required configurations. Ensure that the `Light1_channel`, `Light2_channel` and `CameraMountPitch_channel` "
                    " are provided for GPIO.",
                    gpio.name.c_str());
                return hardware_interface::CallbackReturn::ERROR;
            };
            hw_vehicle_struct.light1channel = std::stoi(gpio.parameters.at("Light1_channel"));
            hw_vehicle_struct.light2channel = std::stoi(gpio.parameters.at("Light2_channel"));
            hw_vehicle_struct.cameraMountPitch_channel = std::stoi(gpio.parameters.at("CameraMountPitch_channel"));

            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Light1_channel: %d", hw_vehicle_struct.light1channel);
            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Light2_channel: %d", hw_vehicle_struct.light2channel);
            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "CameraMountPitch_channel: %d", hw_vehicle_struct.cameraMountPitch_channel);

            // Navigation/diagnostics, disturbance observer and 21 identification fields.
            constexpr std::size_t expected_gpio_state_interfaces = 249;
            if (gpio.state_interfaces.size() != expected_gpio_state_interfaces)
            {
                RCLCPP_FATAL(
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "GPIO '%s' has %zu state interfaces. %zu expected.", gpio.name.c_str(),
                    gpio.state_interfaces.size(), expected_gpio_state_interfaces);
                return hardware_interface::CallbackReturn::ERROR;
            }
            // RRBotSystemMultiInterface has exactly 28 gpio command interfaces
            if (gpio.command_interfaces.size() != 28)
            {
                RCLCPP_FATAL(
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "GPIO '%s'has %zu command interfaces. 28 expected.", gpio.name.c_str(),
                    gpio.command_interfaces.size());
                return hardware_interface::CallbackReturn::ERROR;
            }
        };

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    void BlueRovSystemMultiInterfaceHardware::reset_navigation_prior()
    {
        // Initialize state estimate vector (18x1)
        x_est_ = casadi::DM::zeros(18, 1);
        // Initialize state covariance as a 18x18 identity scaled by a small value.
        P_est_ = casadi::DM::eye(18) * 0.001;
        disturbance_covariance_.fill(0.0);
        if (use_disturbance_ekf_)
            for (int i = 12; i < 18; ++i) P_est_(i, i) = 1.0;
        estimator_initialized_ = false;
        estimator_valid_ = 0.0;
        estimator_step_ = 0.0;
        disturbance_metadata_.reset();
        estimator_applied_input_ = casadi::DM::zeros(6, 1);
        estimated_disturbance_.fill(0.0);
        // right after P_ = diag(Q_vector) and R_ = diag(R_vector);
        for (std::size_t i = 0; i < 18; ++i)
        {
            P_diag_[i] = double(P_est_(i, i));
            if (use_disturbance_ekf_ && i >= 12) for (int j=0;j<6;++j)
                disturbance_covariance_[6*(i-12)+j]=double(P_est_(i,12+j));
        }

        first_imu_read = true;
        navigation_sensors_valid_ = false;
        navigation_validity_.fill(0.0);
        navigation_reinitialization_required_ = false;
    }

    hardware_interface::CallbackReturn BlueRovSystemMultiInterfaceHardware::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        constexpr auto DEFAULT_TRANSFORM_TOPIC = "/tf";
        {
            std::scoped_lock lock(imu_mutex_, mavlink_mutex_, dvl_data_mutex_);
            imu_new_msg_ = pressure_new_ = estimator_dvl_new_ = false;
            imu_received_ = pressure_received_ = dvl_received_ = {};
            identification_received_ = {};
            last_imu_stamp_ = -1;
            last_raw_imu_stamp_ = -1;
            raw_imu_received_={};raw_imu_new_.fill(0.);raw_imu_measurement_.fill(0.);
            last_pressure_stamp_ = 0;
            last_dvl_stamp_ = -1.0;
            dvl_valid_velocity_.fill(0.);
            dvl_valid_covariance_ = {};
            first_imu_read = true;
            navigation_validity_.fill(0.0);
        }
        // setup realtime buffers, ROS publishers ...
        try
        {
            // Initialize node
            node_topics_interface_ = std::make_shared<rclcpp::Node>(system_name + "_topics_interface");
        active_model_endpoint_.start(node_topics_interface_,hw_vehicle_struct.robot_prefix,false,true);
            configure_sensor_measurements();
            // Initialize executor and add node
            executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
            // executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();

            executor_->add_node(node_topics_interface_);

            // Start spinning in a separate thread
            spin_thread_ = std::thread([this]()
                                       { executor_->spin(); });

            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                        "Started executor and spinning node_topics_interface: %s", node_topics_interface_->get_name());

            tfBuffer_ = std::make_unique<tf2_ros::Buffer>(node_topics_interface_->get_clock());
            tfListener_ = std::make_unique<tf2_ros::TransformListener>(*tfBuffer_);

            // Initialize the StaticTransformBroadcaster
            static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_topics_interface_);

            // override_rc publisher
            override_rc_pub_ = rclcpp::create_publisher<mavros_msgs::msg::OverrideRCIn>(node_topics_interface_,
                                                                                        "mavros/rc/override",
                                                                                        rclcpp::SystemDefaultsQoS());

            // tf publisher
            transform_publisher_ = rclcpp::create_publisher<tf>(node_topics_interface_,
                                                                DEFAULT_TRANSFORM_TOPIC,
                                                                rclcpp::SystemDefaultsQoS());
            realtime_transform_publisher_ =
                std::make_shared<realtime_tools::RealtimePublisher<tf>>(
                    transform_publisher_);

            auto &transform_message = realtime_transform_publisher_->msg_;
            transform_message.transforms.resize(1);

            // Match the MAVROS sensor publishers with bounded best-effort queues.
            auto imu_callback =
                [this](const std::shared_ptr<sensor_msgs::msg::Imu> imu_msg) -> void
            {
                imu_callback_count_.fetch_add(1, std::memory_order_relaxed);
                {
                    std::lock_guard<std::mutex> lock(imu_mutex_);
                    if (imu_msg->header.frame_id != "base_link" &&
                        imu_msg->header.frame_id != hw_vehicle_struct.body_frame_id) {
                        ++imu_frame_rejections_;
                        return;
                    }
                    const int64_t stamp = rclcpp::Time(imu_msg->header.stamp).nanoseconds();
                    if (stamp <= last_imu_stamp_) { ++imu_stamp_rejections_; return; }
                    if (imu_msg->orientation_covariance[0] < 0) { ++imu_orientation_rejections_; return; }

                    hw_vehicle_struct.imu_state.orientation_w = imu_msg->orientation.w;
                    hw_vehicle_struct.imu_state.orientation_x = imu_msg->orientation.x;
                    hw_vehicle_struct.imu_state.orientation_y = imu_msg->orientation.y;
                    hw_vehicle_struct.imu_state.orientation_z = imu_msg->orientation.z;

                    // Convert the geometry_msgs quaternion to a tf2 quaternion
                    tf2::Quaternion imu_q;
                    tf2::fromMsg(imu_msg->orientation, imu_q);
                    if (!std::isfinite(imu_q.length2()) || imu_q.length2() < 1e-12) return;
                    imu_q.normalize();
                    last_imu_stamp_ = stamp;
                    imu_received_ = std::chrono::steady_clock::now();
                    ++imu_accepted_count_;

                    // Convert quaternion to roll, pitch, yaw
                    tf2::Matrix3x3(imu_q).getRPY(hw_vehicle_struct.imu_state.roll,
                                                 hw_vehicle_struct.imu_state.pitch,
                                                 hw_vehicle_struct.imu_state.yaw);

                    hw_vehicle_struct.imu_state.angular_vel_x = imu_msg->angular_velocity.x;
                    hw_vehicle_struct.imu_state.angular_vel_y = imu_msg->angular_velocity.y;
                    hw_vehicle_struct.imu_state.angular_vel_z = imu_msg->angular_velocity.z;

                    hw_vehicle_struct.imu_state.linear_acceleration_x = imu_msg->linear_acceleration.x;
                    hw_vehicle_struct.imu_state.linear_acceleration_y = imu_msg->linear_acceleration.y;
                    hw_vehicle_struct.imu_state.linear_acceleration_z = imu_msg->linear_acceleration.z;

                    imu_new_msg_ = true;
                }
            };

            auto best_effort_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
            auto volatile_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();

            imu_subscriber_ =
                node_topics_interface_->create_subscription<sensor_msgs::msg::Imu>(
                    "/mavros/imu/data", best_effort_qos, imu_callback);
            // /imu/data re-stamps cached acceleration with attitude time. Consume
            // actual raw IMU packets separately so old samples are never re-fused.
            raw_imu_subscriber_=node_topics_interface_->create_subscription<sensor_msgs::msg::Imu>(
                "/mavros/imu/data_raw", best_effort_qos,
                [this](sensor_msgs::msg::Imu::ConstSharedPtr m){receive_raw_imu(*m);});

            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                        "Subscribed to /mavros/imu/data with Best Effort QoS");

            mavlink_sub_ = node_topics_interface_->create_subscription<mavros_msgs::msg::Mavlink>(
                "/uas1/mavlink_source",
                rclcpp::QoS(rclcpp::KeepLast(100)).best_effort(),
                std::bind(&BlueRovSystemMultiInterfaceHardware::mavlink_data_handler, this, std::placeholders::_1));
            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                        "Subscribed to /uas1/mavlink_source for MAVLink messages.");

            // Subscribe to /alpha/lights
            light_subscriber_ = node_topics_interface_->create_subscription<std_msgs::msg::Float32>(
                "/alpha/lights",
                volatile_qos,
                std::bind(&BlueRovSystemMultiInterfaceHardware::light_callback, this, std::placeholders::_1));

            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Subscribed to /alpha/lights with Reliable QoS");

            // Subscribe to /alpha/cameraMountPitch
            camera_mount_pitch_subscriber_ = node_topics_interface_->create_subscription<std_msgs::msg::Float32>(
                "/alpha/cameraMountPitch",
                volatile_qos,
                std::bind(&BlueRovSystemMultiInterfaceHardware::cameraMountPitch_callback, this, std::placeholders::_1));

            RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Subscribed to /alpha/cameraMountPitch with Reliable QoS");

            if (use_dvl_)
            {
                try
                {
                    // DVL is hardware optional; a missing network sensor must not block vehicle startup.
                    dvl_velocity_publisher_ = rclcpp::create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
                        node_topics_interface_, "/dvl/twist", rclcpp::SystemDefaultsQoS());
                    realtime_dvl_velocity_publisher_ =
                        std::make_shared<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistWithCovarianceStamped>>(
                            dvl_velocity_publisher_);

                    RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                                "DVL velocity realtime publisher initialized on topic /dvl/twist.");

                    dvl_driver_.subscribe([this](const nlohmann::json &msg)
                                          {
                        // This lambda runs in the DVLDriver poll thread whenever new JSON arrives.
                        dvl_msg = blue::dynamics::DVLMessage::from_json(msg);

                        std::lock_guard<std::mutex> lock(dvl_data_mutex_);

                        switch (dvl_msg.message_type) {
                            case blue::dynamics::DVLMessageType::VELOCITY: {
                                dv_vel = std::get<blue::dynamics::DVLVelocityMessage>(dvl_msg.data);
                                receive_dvl_velocity(dv_vel);
                                break;
                            }
                            case blue::dynamics::DVLMessageType::POSITION_LOCAL: {
                                dvl_pose = std::get<blue::dynamics::DVLPoseMessage>(dvl_msg.data);
                                hw_vehicle_struct.dvl_state.format = dvl_pose.format;
                                hw_vehicle_struct.dvl_state.pitch = dvl_pose.pitch;
                                hw_vehicle_struct.dvl_state.roll = dvl_pose.roll;
                                hw_vehicle_struct.dvl_state.status = dvl_pose.status;
                                hw_vehicle_struct.dvl_state.std_dev = dvl_pose.std_dev;
                                hw_vehicle_struct.dvl_state.ts = dvl_pose.ts;
                                hw_vehicle_struct.dvl_state.type = dvl_pose.type;
                                hw_vehicle_struct.dvl_state.x = dvl_pose.x;
                                hw_vehicle_struct.dvl_state.y = dvl_pose.y;
                                hw_vehicle_struct.dvl_state.yaw = dvl_pose.yaw;
                                hw_vehicle_struct.dvl_state.z = dvl_pose.z;
                                break;
                            }
                            case blue::dynamics::DVLMessageType::UNKNOWN:
                            default:
                                RCLCPP_WARN(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Received unknown DVL message type.");
                                break;
                        } });

                    dvl_driver_.start(dvl_host_, dvl_port_);
                }
                catch (const std::exception &e)
                {
                    RCLCPP_WARN(
                        rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                        "DVL disabled after startup failure at %s:%d: %s",
                        dvl_host_.c_str(), dvl_port_, e.what());
                    use_dvl_ = false;
                    dvl_velocity_publisher_.reset();
                    realtime_dvl_velocity_publisher_.reset();
                }
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "DVL disabled.");
            }
        }
        catch (const std::exception &e)
        {
            fprintf(
                stderr, "Exception thrown during publisher creation at configure stage with message : %s \n",
                e.what());
            return CallbackReturn::ERROR;
        }

        // Process noise covariance: 18x18, scaled by 0.01
        casadi::DM Q_vector = casadi::DM::zeros(18, 1);
        Q_vector(0) = 0.001;
        Q_vector(1) = 0.001;
        Q_vector(2) = 0.001;
        Q_vector(3) = 0.001;
        Q_vector(4) = 0.001;
        Q_vector(5) = 0.001;
        Q_vector(6) = 0.001;
        Q_vector(7) = 0.001;
        Q_vector(8) = 0.001;
        Q_vector(9) = 0.001;
        Q_vector(10) = 0.001;
        Q_vector(11) = 0.001;
        // Continuous covariance intensity; discretized with each prediction period.
        // Provisional hardware tuning, not a real-sensor calibration.
        for (int i = 12; i < 18; ++i) Q_vector(i) = wrench_intensity_[i-12];
        Q_ = casadi::DM::diag(Q_vector);
        Q_(casadi::Slice(12,18),casadi::Slice(12,18))=wrench_covariance_;

        // Depth and delivered AHRS Euler variances are calibrated independently.
        // DVL covariance is populated from each accepted A50 packet in read().
        R_ = casadi::DM::eye(7);
        for (int i=0; i<4; ++i) R_(i,i) = depth_attitude_variances_[i];
        ekf_process_covariance_=Q_;ekf_measurement_covariance_=R_;
        if (!use_disturbance_ekf_) {
            Q_ = kinematic_vehicle_process_covariance();
            R_ = kinematic_vehicle_measurement_covariance();
        }

        reset_navigation_prior();
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "Initialized P_est_, Q_, and R_ for Kalman filter.");

        RCLCPP_INFO(
            rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "configure successful");
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface>
    BlueRovSystemMultiInterfaceHardware::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        state_interfaces.emplace_back(hw_vehicle_struct.robot_prefix + "camera_mount_joint",
            hardware_interface::HW_IF_POSITION, &hw_vehicle_struct.camera_mount_pitch_position);
        for (std::size_t i = 0; i + 1 < get_hardware_info().joints.size(); i++)
        {
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, hardware_interface::HW_IF_POSITION, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.position));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.velocity));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, hardware_interface::HW_IF_ACCELERATION, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.acceleration));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.rc_pwm));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.effort));

            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_SIM_TIME, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.sim_time));
            state_interfaces.emplace_back(hardware_interface::StateInterface(
                get_hardware_info().joints[i].name, custom_hardware_interface::HW_IF_SIM_PERIOD, &hw_vehicle_struct.hw_thrust_structs_[i].current_state_.sim_period));
        }

        // 0-2: Position
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[0].name, &hw_vehicle_struct.current_state_.position_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[1].name, &hw_vehicle_struct.current_state_.position_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[2].name, &hw_vehicle_struct.current_state_.position_z));

        // 3-5: Orientation (roll, pitch, yaw)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[3].name, &hw_vehicle_struct.current_state_.roll));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[4].name, &hw_vehicle_struct.current_state_.pitch));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[5].name, &hw_vehicle_struct.current_state_.yaw));

        // 6-9: Body Orientation (quaternion)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[6].name, &hw_vehicle_struct.current_state_.orientation_w));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[7].name, &hw_vehicle_struct.current_state_.orientation_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[8].name, &hw_vehicle_struct.current_state_.orientation_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[9].name, &hw_vehicle_struct.current_state_.orientation_z));

        // 10-12: Linear Velocity (u, v, w)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[10].name, &hw_vehicle_struct.current_state_.u));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[11].name, &hw_vehicle_struct.current_state_.v));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[12].name, &hw_vehicle_struct.current_state_.w));

        // 13-15: Angular Velocity (p, q, r)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[13].name, &hw_vehicle_struct.current_state_.p));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[14].name, &hw_vehicle_struct.current_state_.q));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[15].name, &hw_vehicle_struct.current_state_.r));

        // 16-18: Linear Acceleration
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[16].name, &hw_vehicle_struct.current_state_.du));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[17].name, &hw_vehicle_struct.current_state_.dv));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[18].name, &hw_vehicle_struct.current_state_.dw));

        // 19-21: Angular Acceleration
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[19].name, &hw_vehicle_struct.current_state_.dp));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[20].name, &hw_vehicle_struct.current_state_.dq));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[21].name, &hw_vehicle_struct.current_state_.dr));

        // 22-24: Force
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[22].name, &hw_vehicle_struct.current_state_.Fx));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[23].name, &hw_vehicle_struct.current_state_.Fy));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[24].name, &hw_vehicle_struct.current_state_.Fz));

        // 25-27: Torque
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[25].name, &hw_vehicle_struct.current_state_.Tx));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[26].name, &hw_vehicle_struct.current_state_.Ty));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[27].name, &hw_vehicle_struct.current_state_.Tz));

        // 28-29: Simulation time and period
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[28].name, &hw_vehicle_struct.sim_time));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[29].name, &hw_vehicle_struct.sim_period));

        // 30-42: IMU interfaces
        // 30-32: IMU angles (roll, pitch, yaw)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[30].name, &hw_vehicle_struct.imu_state.roll));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[31].name, &hw_vehicle_struct.imu_state.pitch));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[32].name, &hw_vehicle_struct.imu_state.yaw));

        // 33-35: IMU angles (roll, pitch, yaw) unwrap
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[33].name, &hw_vehicle_struct.imu_state.roll_unwrap));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[34].name, &hw_vehicle_struct.imu_state.pitch_unwrap));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[35].name, &hw_vehicle_struct.imu_state.yaw_unwrap));

        // 36-39: IMU orientation (quaternion)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[36].name, &hw_vehicle_struct.imu_state.orientation_w));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[37].name, &hw_vehicle_struct.imu_state.orientation_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[38].name, &hw_vehicle_struct.imu_state.orientation_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[39].name, &hw_vehicle_struct.imu_state.orientation_z));

        // 40-42: IMU angular velocity
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[40].name, &hw_vehicle_struct.imu_state.angular_vel_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[41].name, &hw_vehicle_struct.imu_state.angular_vel_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[42].name, &hw_vehicle_struct.imu_state.angular_vel_z));

        // 43-45: IMU linear acceleration
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[43].name, &hw_vehicle_struct.imu_state.linear_acceleration_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[44].name, &hw_vehicle_struct.imu_state.linear_acceleration_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[45].name, &hw_vehicle_struct.imu_state.linear_acceleration_z));

        // 46: Depth measurement
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[46].name, &hw_vehicle_struct.depth_from_pressure2));

        // 47-49: DVL gyro (roll, pitch, yaw)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[47].name, &hw_vehicle_struct.dvl_state.roll));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[48].name, &hw_vehicle_struct.dvl_state.pitch));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[49].name, &hw_vehicle_struct.dvl_state.yaw));

        // 50-52: DVL speed (x, y, z)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[50].name, &hw_vehicle_struct.dvl_state.vx));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[51].name, &hw_vehicle_struct.dvl_state.vy));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[52].name, &hw_vehicle_struct.dvl_state.vz));

        // 53-55: State Estimation Position
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[53].name, &hw_vehicle_struct.estimate_state_.position_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[54].name, &hw_vehicle_struct.estimate_state_.position_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[55].name, &hw_vehicle_struct.estimate_state_.position_z));

        // 56-58: State Estimation Orientation (roll, pitch, yaw)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[56].name, &hw_vehicle_struct.estimate_state_.roll));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[57].name, &hw_vehicle_struct.estimate_state_.pitch));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[58].name, &hw_vehicle_struct.estimate_state_.yaw));

        // 59-62: State Estimation Body Orientation (quaternion)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[59].name, &hw_vehicle_struct.estimate_state_.orientation_w));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[60].name, &hw_vehicle_struct.estimate_state_.orientation_x));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[61].name, &hw_vehicle_struct.estimate_state_.orientation_y));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[62].name, &hw_vehicle_struct.estimate_state_.orientation_z));

        // 63-65: State Estimation Linear Velocity (u, v, w)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[63].name, &hw_vehicle_struct.estimate_state_.u));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[64].name, &hw_vehicle_struct.estimate_state_.v));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[65].name, &hw_vehicle_struct.estimate_state_.w));

        // 66-68: State Estimation Angular Velocity (p, q, r)
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[66].name, &hw_vehicle_struct.estimate_state_.p));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[67].name, &hw_vehicle_struct.estimate_state_.q));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[68].name, &hw_vehicle_struct.estimate_state_.r));

        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[69].name, &P_diag_[0]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[70].name, &P_diag_[1]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[71].name, &P_diag_[2]));

        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[72].name, &P_diag_[3]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[73].name, &P_diag_[4]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[74].name, &P_diag_[5]));

        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[75].name, &P_diag_[6]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[76].name, &P_diag_[7]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[77].name, &P_diag_[8]));

        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[78].name, &P_diag_[9]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[79].name, &P_diag_[10]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[80].name, &P_diag_[11]));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[81].name, &control_power_));
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].state_interfaces[82].name, &control_energy_));
        const std::array<std::string, 6> axes = {"force.x", "force.y", "force.z",
                                                               "torque.x", "torque.y", "torque.z"};
        for (std::size_t i = 0; i < estimator_model_readback_.size(); ++i)
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "estimator_nominal_parameter." + std::to_string(i), &estimator_model_readback_[i]);
        for (int i = 0; i < 6; ++i) {
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "estimated_disturbance." + axes[i], &estimated_disturbance_[i]);
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "estimated_disturbance.variance." + axes[i], &disturbance_covariance_[7*i]);
        }
        disturbance_metadata_.export_interfaces(get_hardware_info().gpios[0].name, state_interfaces);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name, "estimator_valid", &estimator_valid_);
        const std::array<std::string, 4> navigation_names{
            "imu_valid", "pressure_valid", "dvl_valid", "estimator_valid"};
        for (std::size_t i = 0; i < navigation_names.size(); ++i)
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "navigation." + navigation_names[i], &navigation_validity_[i]);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name, "estimator_step", &estimator_step_);
        for (std::size_t i=0;i<6;++i)
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "estimator_noise.intensity."+std::to_string(i), &noise_adaptation_.active_density[i]);
        const std::array<std::string,6> noise_status_names{
            "enabled", "applied_fit_count", "dropped", "failed", "fit_seconds", "endpoint_step"};
        for (std::size_t i=0;i<noise_status_names.size();++i)
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "estimator_noise."+noise_status_names[i], &noise_adaptation_.diagnostics[i]);
        auto identification_interface = [&](const std::string &name,double &value) {
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "identification."+name,&value);
        };
        identification_interface("valid",identification_sample_.valid);
        identification_interface("generation",identification_sample_.generation);
        identification_interface("step",identification_sample_.step);
        identification_interface("time",identification_sample_.time);
        identification_interface("period",identification_sample_.period);
        identification_interface("depth",identification_sample_.depth);
        for(int i=0;i<3;++i)
            identification_interface("attitude."+std::to_string(i),identification_sample_.attitude[i]);
        for(int i=0;i<6;++i) {
            identification_interface("velocity."+std::to_string(i),identification_sample_.velocity[i]);
            identification_interface("wrench."+std::to_string(i),identification_sample_.wrench[i]);
        }
        for (std::size_t i=0;i<6;++i) for (std::size_t j=0;j<6;++j)
            state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
                "estimated_disturbance.covariance."+std::to_string(i)+"."+std::to_string(j),
                &disturbance_covariance_[6*i+j]);
        // Posterior model acceleration; keep physical/raw acceleration separately.
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
            "linear_acceleration_estimate.x", &hw_vehicle_struct.current_state_.du);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
            "linear_acceleration_estimate.y", &hw_vehicle_struct.current_state_.dv);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
            "linear_acceleration_estimate.z", &hw_vehicle_struct.current_state_.dw);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
            "angular_acceleration_estimate.x", &hw_vehicle_struct.current_state_.dp);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
            "angular_acceleration_estimate.y", &hw_vehicle_struct.current_state_.dq);
        state_interfaces.emplace_back(get_hardware_info().gpios[0].name,
            "angular_acceleration_estimate.z", &hw_vehicle_struct.current_state_.dr);
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface>
    BlueRovSystemMultiInterfaceHardware::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[0].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[0].command_state_.command_pwm));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[1].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[1].command_state_.command_pwm));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[2].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[2].command_state_.command_pwm));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[3].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[3].command_state_.command_pwm));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[4].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[4].command_state_.command_pwm));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[5].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[5].command_state_.command_pwm));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[6].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[6].command_state_.command_pwm));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().joints[7].name, custom_hardware_interface::HW_IF_PWM, &hw_vehicle_struct.hw_thrust_structs_[7].command_state_.command_pwm));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[0].name, &hw_vehicle_struct.command_state_.position_x));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[1].name, &hw_vehicle_struct.command_state_.position_y));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[2].name, &hw_vehicle_struct.command_state_.position_z));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[3].name, &hw_vehicle_struct.command_state_.roll));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[4].name, &hw_vehicle_struct.command_state_.pitch));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[5].name, &hw_vehicle_struct.command_state_.yaw));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[6].name, &hw_vehicle_struct.command_state_.orientation_w));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[7].name, &hw_vehicle_struct.command_state_.orientation_x));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[8].name, &hw_vehicle_struct.command_state_.orientation_y));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[9].name, &hw_vehicle_struct.command_state_.orientation_z));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[10].name, &hw_vehicle_struct.command_state_.u));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[11].name, &hw_vehicle_struct.command_state_.v));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[12].name, &hw_vehicle_struct.command_state_.w));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[13].name, &hw_vehicle_struct.command_state_.p));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[14].name, &hw_vehicle_struct.command_state_.q));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[15].name, &hw_vehicle_struct.command_state_.r));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[16].name, &hw_vehicle_struct.command_state_.du));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[17].name, &hw_vehicle_struct.command_state_.dv));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[18].name, &hw_vehicle_struct.command_state_.dw));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[19].name, &hw_vehicle_struct.command_state_.dp));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[20].name, &hw_vehicle_struct.command_state_.dq));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[21].name, &hw_vehicle_struct.command_state_.dr));

        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[22].name, &hw_vehicle_struct.command_state_.Fx));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[23].name, &hw_vehicle_struct.command_state_.Fy));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[24].name, &hw_vehicle_struct.command_state_.Fz));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[25].name, &hw_vehicle_struct.command_state_.Tx));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[26].name, &hw_vehicle_struct.command_state_.Ty));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            get_hardware_info().gpios[0].name, get_hardware_info().gpios[0].command_interfaces[27].name, &hw_vehicle_struct.command_state_.Tz));

        return command_interfaces;
    }

    hardware_interface::return_type BlueRovSystemMultiInterfaceHardware::prepare_command_mode_switch(
        const std::vector<std::string> & /*start_interfaces*/,
        const std::vector<std::string> & /*stop_interfaces*/)
    {
        RCLCPP_INFO(
            rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Command Mode Switch successful");
        return hardware_interface::return_type::OK;
    }

    hardware_interface::CallbackReturn BlueRovSystemMultiInterfaceHardware::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        identification_sample_.reset();
        RCLCPP_INFO(
            rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Activating... please wait...");

        publishStaticPoseTransform();

        if (!stop_thrusters())
        {
            return hardware_interface::CallbackReturn::ERROR;
        }
        try
        {
            rt_override_rc_pub_ = std::make_unique<realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>>(override_rc_pub_);
            rt_override_rc_pub_->lock();
            rt_override_rc_pub_->msg_.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_NOCHANGE);
            rt_override_rc_pub_->unlock();
        }
        catch (const std::exception &error)
        {
            RCLCPP_ERROR(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                         "Cannot start thruster command publisher: %s", error.what());
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(
            rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "System successfully activated!");
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn BlueRovSystemMultiInterfaceHardware::on_deactivate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        identification_sample_.reset();
        RCLCPP_INFO(
            rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Deactivating... please wait...");

        if (!stop_thrusters())
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Successfully deactivated!");
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type BlueRovSystemMultiInterfaceHardware::read(
        const rclcpp::Time &time, const rclcpp::Duration &period)
    {
        active_model_endpoint_.apply_pending([this](const msg::ActiveModel &m){apply_active_model(m);});
        delta_seconds = period.seconds();
        time_seconds = time.seconds();
        navigation_validity_.fill(0.0);

        // A coherent snapshot and single-consumption flags are protected together.
        std::unique_lock<std::mutex> imu_lock(imu_mutex_, std::defer_lock);
        std::unique_lock<std::mutex> pressure_lock(mavlink_mutex_, std::defer_lock);
        std::unique_lock<std::mutex> dvl_lock(dvl_data_mutex_, std::defer_lock);
        std::lock(imu_lock, pressure_lock, dvl_lock);
        const auto now = std::chrono::steady_clock::now();
        const auto oldest = std::min({imu_received_, pressure_received_, dvl_received_});
        const auto newest = std::max({imu_received_, pressure_received_, dvl_received_});
        const auto fresh = [&](const auto &stamp, double timeout) {
            return stamp != std::chrono::steady_clock::time_point{} &&
                std::chrono::duration<double>(now - stamp).count() <= timeout;
        };
        const auto &imu = hw_vehicle_struct.imu_state;
        const bool imu_fresh = fresh(imu_received_, imu_timeout_s_) &&
            std::isfinite(imu.roll) && std::isfinite(imu.pitch) && std::isfinite(imu.yaw);
        const bool pressure_fresh = fresh(pressure_received_, pressure_timeout_s_) &&
            std::isfinite(hw_vehicle_struct.depth_from_pressure2);
        if (use_disturbance_ekf_ && estimator_dvl_new_ && !update_dvl_measurement_covariance()) {
            hw_vehicle_struct.dvl_state.velocity_valid = false;
            estimator_dvl_new_ = false;
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                *node_topics_interface_->get_clock(), 5000,
                "A50 covariance is invalid; skipping velocity observation, disturbance estimate invalid");
        }
        // Receipt age and the device validity flag remain telemetry. The
        // April 2025 kinematic path uses the latest stored DVL packet each
        // read, without an age/validity veto or command cancellation.
        const bool dvl_observation_recent = use_dvl_ && fresh(dvl_received_, dvl_timeout_s_);
        const bool dvl_fresh = use_disturbance_ekf_
            ? dvl_observation_recent && hw_vehicle_struct.dvl_state.velocity_valid &&
                std::all_of(dvl_valid_velocity_.begin(), dvl_valid_velocity_.end(),
                            [](double v){return std::isfinite(v);})
            : use_dvl_;
        navigation_validity_[1] = pressure_fresh ? 1.0 : 0.0;
        navigation_validity_[2] = dvl_observation_recent && hw_vehicle_struct.dvl_state.velocity_valid ? 1.0 : 0.0;
        navigation_sensors_valid_ = imu_fresh && pressure_fresh;
        const bool full_observation = navigation_sensors_valid_ && dvl_fresh && hw_vehicle_struct.dvl_state.velocity_valid;
        const bool raw_fresh=fresh(raw_imu_received_,imu_timeout_s_);
        // Tracking needs observed angular velocity as well as AHRS attitude;
        // a finite prediction alone does not make IMU feedback available.
        navigation_validity_[0] = imu_fresh && (!use_disturbance_ekf_ || (raw_fresh && raw_imu_available_[0] &&
            std::all_of(raw_imu_measurement_.begin(), raw_imu_measurement_.begin()+3,
                [](double value) { return std::isfinite(value); }))) ? 1.0 : 0.0;
        if (use_disturbance_ekf_) noise_adaptation_.before_prediction(Q_, full_observation && raw_fresh &&
            raw_imu_available_[0] && raw_imu_available_[1]);
        // Identification keeps its coherent raw-sensor endpoint contract. EKF
        // measurement consumption must not determine this independent cadence.
        const bool identification_ready = full_observation &&
            imu_received_ > identification_received_[0] &&
            pressure_received_ > identification_received_[1] &&
            dvl_received_ > identification_received_[2] &&
            std::chrono::duration<double>(newest - oldest).count() <= 0.05;
        if (!navigation_sensors_valid_) {
            identification_sample_.reset();
            estimator_valid_ = 0.0;
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                *node_topics_interface_->get_clock(), 5000,
                "Sensor dropout: IMU fresh=%d pressure fresh=%d; observation updates unavailable; "
                "imu_callbacks=%lu accepted=%lu frame_rejections=%lu stamp_rejections=%lu orientation_rejections=%lu",
                imu_fresh, pressure_fresh,
                static_cast<unsigned long>(imu_callback_count_.load()),
                static_cast<unsigned long>(imu_accepted_count_.load()),
                static_cast<unsigned long>(imu_frame_rejections_.load()),
                static_cast<unsigned long>(imu_stamp_rejections_.load()),
                static_cast<unsigned long>(imu_orientation_rejections_.load()));
            // Initialize only from actual observations. After initialization,
            // continue prediction/TF and available corrections, with validity
            // false, rather than repeatedly resetting P. Command transport is
            // independent; tracking consumers must check navigation validity.
            if (!estimator_initialized_) return hardware_interface::return_type::OK;
        }
        if (use_disturbance_ekf_ && !full_observation) {
            identification_sample_.reset();
            estimator_valid_ = 0.0;
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                *node_topics_interface_->get_clock(), 5000,
                "Full sensor set unavailable (IMU=%d pressure=%d DVL latest=%d recent=%d): predicting with available updates; disturbance and identification invalid",
                imu_fresh, pressure_fresh, int(hw_vehicle_struct.dvl_state.velocity_valid), dvl_fresh);
        }
        if (use_disturbance_ekf_ && navigation_reinitialization_required_)
            return hardware_interface::return_type::OK;
        if (!std::isfinite(delta_seconds) || delta_seconds <= 0.0 ||
            (use_disturbance_ekf_ && delta_seconds > 0.5)) {
            if (use_disturbance_ekf_) noise_adaptation_.before_prediction(Q_, false);
            navigation_sensors_valid_ = false;
            identification_sample_.reset();
            estimator_valid_ = 0.0;
            estimator_initialized_ = false;
            navigation_reinitialization_required_ = use_disturbance_ekf_;
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                *node_topics_interface_->get_clock(), 5000,
                "Navigation prediction period invalid; retaining last finite state");
            return hardware_interface::return_type::OK;
        }

        // Copy and consume sensor inputs together. Estimation never holds the
        // callback mutexes or clears flags belonging to a later observation.
        auto imu_snapshot = hw_vehicle_struct.imu_state;
        const double pressure_depth = hw_vehicle_struct.depth_from_pressure2;
        const auto dvl_velocity = dvl_valid_velocity_;
        const auto raw_measurement = raw_imu_measurement_;
        auto raw_mask = raw_imu_new_;
        const auto raw_available = raw_imu_available_;
        const bool imu_new = imu_new_msg_;
        const bool pressure_new = pressure_new_;
        const bool dvl_new = estimator_dvl_new_;
        const std::array<std::chrono::steady_clock::time_point, 3> sensor_received{
            imu_received_, pressure_received_, dvl_received_};
        imu_new_msg_ = pressure_new_ = estimator_dvl_new_ = false;
        raw_imu_new_.fill(0.);
        // This raw DVL publication uses the same protected sensor snapshot.
        if (new_dvl_data_available_) publishDVLVelocity(time);
        new_dvl_data_available_ = false;
        imu_lock.unlock();
        pressure_lock.unlock();
        dvl_lock.unlock();

        if (first_imu_read)
        {
            last_wrapped_roll = imu_snapshot.roll;
            unwrap_roll_rt = imu_snapshot.roll;

            last_wrapped_pitch = imu_snapshot.pitch;
            unwrap_pitch_rt = imu_snapshot.pitch;

            last_wrapped_yaw = imu_snapshot.yaw;
            unwrap_yaw_rt = imu_snapshot.yaw;

            first_imu_read = false;
        };
        std::vector<casadi::DM> roll_wrapping_inputs = {imu_snapshot.roll, last_wrapped_roll, unwrap_roll_rt};
        std::vector<casadi::DM> roll_wrap_res = utils_service.unwrap(roll_wrapping_inputs);

        // Extract result
        unwrap_roll_rt = roll_wrap_res[0];
        last_wrapped_roll = roll_wrap_res[1];

        std::vector<casadi::DM> pitch_wrapping_inputs = {imu_snapshot.pitch, last_wrapped_pitch, unwrap_pitch_rt};
        std::vector<casadi::DM> pitch_wrap_res = utils_service.unwrap(pitch_wrapping_inputs);

        // Extract result
        unwrap_pitch_rt = pitch_wrap_res[0];
        last_wrapped_pitch = pitch_wrap_res[1];

        std::vector<casadi::DM> yaw_wrapping_inputs = {imu_snapshot.yaw, last_wrapped_yaw, unwrap_yaw_rt};
        std::vector<casadi::DM> yaw_wrap_res = utils_service.unwrap(yaw_wrapping_inputs);

        // Extract result
        unwrap_yaw_rt = yaw_wrap_res[0];
        last_wrapped_yaw = yaw_wrap_res[1];

        imu_snapshot.roll_unwrap = unwrap_roll_rt.scalar();
        imu_snapshot.pitch_unwrap = unwrap_pitch_rt.scalar();
        imu_snapshot.yaw_unwrap = unwrap_yaw_rt.scalar();
        hw_vehicle_struct.imu_state.roll_unwrap = imu_snapshot.roll_unwrap;
        hw_vehicle_struct.imu_state.pitch_unwrap = imu_snapshot.pitch_unwrap;
        hw_vehicle_struct.imu_state.yaw_unwrap = imu_snapshot.yaw_unwrap;

        // measurements
        casadi::DM y_k = casadi::DM::zeros(7, 1);
        {
            y_k(0) = pressure_depth;
            y_k(1) = imu_snapshot.roll_unwrap;
            y_k(2) = -imu_snapshot.pitch_unwrap;
            y_k(3) = -imu_snapshot.yaw_unwrap;
            // Absent velocity entries are placeholders excluded by the mask,
            // never observations of zero velocity.
            if (dvl_fresh) {
                const Eigen::Vector3d velocity = sensor_mounts_.dvl_to_body * Eigen::Vector3d(
                    dvl_velocity[0], dvl_velocity[1], dvl_velocity[2]);
                for (int i=0; i<3; ++i) y_k(4+i) = velocity[i];
            }
        };

        std::vector<casadi::DM> state_est;
        std::vector<casadi::DM> adaptation_prediction;
        std::vector<casadi::DM> corrected;
        const auto previous_state = x_est_;
        const auto previous_covariance = P_est_;
        try {
            for (double value : y_k.nonzeros())
                if (!std::isfinite(value)) throw std::runtime_error("nonfinite measurement");
            if (!use_disturbance_ekf_) {
                auto observation = y_k;
                const Eigen::Vector3d attitude{double(y_k(1)), double(y_k(2)), double(y_k(3))};
                observation(0) = pressure_depth - sensor_mounts_.pressure_depth_offset(attitude);
                const Eigen::Vector3d omega = raw_fresh && raw_available[0]
                    ? Eigen::Vector3d(raw_measurement[0], raw_measurement[1], raw_measurement[2])
                    : Eigen::Vector3d(double(x_est_(9)), double(x_est_(10)), double(x_est_(11)));
                const auto lever_velocity = sensor_mounts_.dvl_lever_velocity(omega);
                if (dvl_fresh) for (int i=0;i<3;++i)
                    observation(4+i) = double(observation(4+i)) - lever_velocity[i];
                casadi::DM mask = casadi::DM::zeros(7,1);
                // Match the original sample-and-hold read contract. New-packet
                // and DVL status flags must not suppress the stored observation.
                for (int i=0;i<4;++i) mask(i) = 1.;
                for (int i=4;i<7;++i) mask(i) = use_dvl_ ? 1. : 0.;
                const auto next = kinematic_update_(std::vector<casadi::DM>{
                    x_est_, P_est_, delta_seconds, observation, Q_, R_, mask});
                state_est = {next[0], next[1], casadi::DM(), casadi::DM(),
                    next[0](casadi::Slice(12,18))};
                estimator_initialized_ = true;
            } else {
                if (!estimator_initialized_) {
                    if (use_disturbance_ekf_) noise_adaptation_.reset(use_disturbance_ekf_ ? Q_ : ekf_process_covariance_);
                    P_est_ = casadi::DM::eye(18) * 0.001;
                    for (int i = 12; i < 18; ++i) P_est_(i,i) = 1.0;
                    x_est_(casadi::Slice(9,18)) = casadi::DM::zeros(9,1);
                    x_est_(casadi::Slice(2, 6)) = y_k(casadi::Slice(0,4));
                    x_est_(2) = double(y_k(0)) - sensor_mounts_.pressure_depth_offset(
                        Eigen::Vector3d(double(y_k(1)),double(y_k(2)),double(y_k(3))));
                    if (dvl_fresh) x_est_(casadi::Slice(6,9)) = y_k(casadi::Slice(4,7));
                    else for (int i=6;i<9;++i) P_est_(i,i)=1.0;
                    if (raw_fresh && raw_available[0]) {
                        const Eigen::Vector3d omega(raw_measurement[0],raw_measurement[1],raw_measurement[2]);
                        const Eigen::Vector3d lever_velocity = sensor_mounts_.dvl_lever_velocity(omega);
                        for (int i=0; i<3; ++i) {
                            x_est_(9+i) = omega[i];
                            if (dvl_fresh) x_est_(6+i) = double(y_k(4+i)) - lever_velocity[i];
                        }
                    }
                    // No truth initialization and no acceleration-as-disturbance states.
                    estimator_initialized_ = true;
                } else {
                    const auto prediction = casadi_reach_alpha_5::predict_disturbance_covariance(
                        estimator_covariance_predict_, x_est_, P_est_, estimator_applied_input_,
                        estimator_nominal_parameters_, delta_seconds, Q_);
                    x_est_ = prediction[0]; P_est_ = prediction[1];
                    adaptation_prediction = prediction;
                }
                casadi::DM mask = casadi::DM::zeros(7,1);
                mask(0) = pressure_new && pressure_fresh ? 1.0 : 0.0;
                for (int i=1;i<4;++i) mask(i) = imu_new && imu_fresh ? 1.0 : 0.0;
                for (int i=4;i<7;++i) mask(i) = dvl_new && dvl_fresh ? 1.0 : 0.0;

                if(!raw_fresh) raw_mask.fill(0.);
                const auto raw=casadi::DM(std::vector<double>(raw_measurement.begin(),raw_measurement.end()));
                const auto full_mask=casadi::DM::vertcat({mask,
                    casadi::DM(std::vector<double>(raw_mask.begin(),raw_mask.end()))});
                sensor_R_(casadi::Slice(0,7),casadi::Slice(0,7))=R_;
                for(int i=0;i<6;++i) sensor_R_(7+i,7+i)=raw_imu_variance_[i];
                corrected = sensor_correct_(std::vector<casadi::DM>{
                    x_est_, P_est_, estimator_applied_input_,estimator_nominal_parameters_,
                    casadi::DM::vertcat({y_k,raw}),sensor_R_,full_mask,
                    full_observation ? 1.0 : 0.0,sensor_offsets_,sensor_gravity_});
                x_est_ = corrected[0]; P_est_ = corrected[1];
                {
                    const auto model = sensor_model_(std::vector<casadi::DM>{
                        x_est_, estimator_applied_input_, estimator_nominal_parameters_,
                        sensor_offsets_, sensor_gravity_});
                    state_est = {x_est_,P_est_,corrected[2],corrected[3],model[2]};
                    state_est[1] = P_est_;
                }
            }
            for (const auto &out : state_est)
                for (double value : out.nonzeros())
                    if (!std::isfinite(value)) throw std::runtime_error("nonfinite EKF output");
            x_est_ = state_est[0];
            P_est_ = state_est[1];
            estimator_valid_ = use_disturbance_ekf_ && full_observation ? 1.0 : 0.0;
            navigation_validity_[3] = 1.0;
            estimator_step_ += 1.0;
            if (use_disturbance_ekf_) disturbance_metadata_.update(node_topics_interface_->now().nanoseconds(), Q_, 12);
            if (!adaptation_prediction.empty())
                noise_adaptation_.after_correction(adaptation_prediction, corrected, delta_seconds,
                    static_cast<uint64_t>(estimator_step_));
        } catch (const std::exception &error) {
            x_est_ = previous_state;
            P_est_ = previous_covariance;
            estimator_initialized_ = false;
            navigation_reinitialization_required_ = use_disturbance_ekf_;
            if (use_disturbance_ekf_) noise_adaptation_.before_prediction(Q_, false);
            navigation_sensors_valid_ = false;
            identification_sample_.reset();
            estimator_valid_ = 0.0;
            navigation_validity_[3] = 0.0;
            RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                         *node_topics_interface_->get_clock(), 5000,
                         "Vehicle state estimator failed: %s", error.what());
            return hardware_interface::return_type::OK;
        }
        // Integrate the held actuator input over all control cycles, but publish
        // a new endpoint only when all three sensor streams have new data.
        std::array<double,6> applied_wrench{};
        for(int i=0;i<6;++i)applied_wrench[i]=double(estimator_applied_input_(i));
        if(full_observation && identification_sample_.advance(delta_seconds,applied_wrench) && identification_ready) {
            const Eigen::Vector3d attitude(imu_snapshot.roll_unwrap,
                -imu_snapshot.pitch_unwrap,-imu_snapshot.yaw_unwrap);
            const Eigen::Vector3d omega(imu_snapshot.angular_vel_x,
                -imu_snapshot.angular_vel_y,-imu_snapshot.angular_vel_z);
            const Eigen::Vector3d velocity = sensor_mounts_.dvl_to_body * Eigen::Vector3d(
                dvl_velocity[0],dvl_velocity[1],dvl_velocity[2])
                - sensor_mounts_.dvl_lever_velocity(omega);
            identification_sample_.observe(pressure_depth -
                sensor_mounts_.pressure_depth_offset(attitude),
                {attitude[0],attitude[1],attitude[2]},
                {velocity[0],velocity[1],velocity[2],omega[0],omega[1],omega[2]});
            identification_received_ = sensor_received;
        }
        for (std::size_t i = 0; i < 18; ++i)
        {
            P_diag_[i] = double(P_est_(i, i));
            if (use_disturbance_ekf_ && i >= 12) for (int j=0;j<6;++j)
                disturbance_covariance_[6*(i-12)+j]=double(P_est_(i,12+j));
        }

        const std::vector<double> x_est_v = dense_vector(x_est_, 18);
        const auto acceleration = dense_vector(state_est[4], 6);
        for (int i = 0; i < 6; ++i) estimated_disturbance_[i] = use_disturbance_ekf_ ? x_est_v[12+i] : 0.;

        // Update the estimated state in your hardware vehicle struct
        hw_vehicle_struct.estimate_state_.position_x = x_est_v[0];
        hw_vehicle_struct.estimate_state_.position_y = x_est_v[1];
        hw_vehicle_struct.estimate_state_.position_z = x_est_v[2];
        hw_vehicle_struct.estimate_state_.setEuler(x_est_v[3], x_est_v[4], x_est_v[5]);
        hw_vehicle_struct.estimate_state_.u = x_est_v[6];
        hw_vehicle_struct.estimate_state_.v = x_est_v[7];
        hw_vehicle_struct.estimate_state_.w = x_est_v[8];
        hw_vehicle_struct.estimate_state_.p = x_est_v[9];
        hw_vehicle_struct.estimate_state_.q = x_est_v[10];
        hw_vehicle_struct.estimate_state_.r = x_est_v[11];
        hw_vehicle_struct.current_state_.du = acceleration[0];
        hw_vehicle_struct.current_state_.dv = acceleration[1];
        hw_vehicle_struct.current_state_.dw = acceleration[2];
        hw_vehicle_struct.current_state_.dp = acceleration[3];
        hw_vehicle_struct.current_state_.dq = acceleration[4];
        hw_vehicle_struct.current_state_.dr = acceleration[5];

        std::vector<DM> pwm_inputs = {{hw_vehicle_struct.hw_thrust_structs_[0].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[1].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[2].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[3].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[4].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[5].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[6].command_state_.command_pwm,
                                       hw_vehicle_struct.hw_thrust_structs_[7].command_state_.command_pwm}};

        std::vector<DM> rads_output_dm = utils_service.pwm2rads(pwm_inputs);
        std::vector<double> rads_output = dense_vector(rads_output_dm.at(0), 8);

        for (std::size_t i = 0; i + 1 < get_hardware_info().joints.size(); i++)
        {
            hw_vehicle_struct.hw_thrust_structs_[i].current_state_.sim_time = time_seconds;
            hw_vehicle_struct.hw_thrust_structs_[i].current_state_.sim_period = delta_seconds;
            hw_vehicle_struct.hw_thrust_structs_[i].current_state_.position += rads_output[i] * delta_seconds;
        }

        hw_vehicle_struct.current_state_.position_x = hw_vehicle_struct.estimate_state_.position_x;
        hw_vehicle_struct.current_state_.position_y = hw_vehicle_struct.estimate_state_.position_y;
        hw_vehicle_struct.current_state_.position_z = hw_vehicle_struct.estimate_state_.position_z;

        hw_vehicle_struct.current_state_.setEuler(hw_vehicle_struct.estimate_state_.roll,
                                                  hw_vehicle_struct.estimate_state_.pitch,
                                                  hw_vehicle_struct.estimate_state_.yaw);

        hw_vehicle_struct.current_state_.u = hw_vehicle_struct.estimate_state_.u;
        hw_vehicle_struct.current_state_.v = hw_vehicle_struct.estimate_state_.v;
        hw_vehicle_struct.current_state_.w = hw_vehicle_struct.estimate_state_.w;
        hw_vehicle_struct.current_state_.p = hw_vehicle_struct.estimate_state_.p;
        hw_vehicle_struct.current_state_.q = hw_vehicle_struct.estimate_state_.q;
        hw_vehicle_struct.current_state_.r = hw_vehicle_struct.estimate_state_.r;

        hw_vehicle_struct.current_state_.Fx = hw_vehicle_struct.command_state_.Fx;
        hw_vehicle_struct.current_state_.Fy = hw_vehicle_struct.command_state_.Fy;
        hw_vehicle_struct.current_state_.Fz = hw_vehicle_struct.command_state_.Fz;
        hw_vehicle_struct.current_state_.Tx = hw_vehicle_struct.command_state_.Tx;
        hw_vehicle_struct.current_state_.Ty = hw_vehicle_struct.command_state_.Ty;
        hw_vehicle_struct.current_state_.Tz = hw_vehicle_struct.command_state_.Tz;

        hw_vehicle_struct.sim_time = time_seconds;
        hw_vehicle_struct.sim_period = delta_seconds;

        hw_vehicle_struct.hw_thrust_structs_[0].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[0].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[1].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[1].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[2].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[2].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[3].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[3].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[4].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[4].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[5].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[5].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[6].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[6].command_state_.command_pwm;
        hw_vehicle_struct.hw_thrust_structs_[7].current_state_.rc_pwm = hw_vehicle_struct.hw_thrust_structs_[7].command_state_.command_pwm;

        // Publish transforms
        publishRealtimePoseTransform();
        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type BlueRovSystemMultiInterfaceHardware::write(
        const rclcpp::Time & time, const rclcpp::Duration & period)
    {
        (void)time;
        delta_seconds = period.seconds();
        DM user_forces = DM::zeros(6, 1);
        user_forces(0) = hw_vehicle_struct.command_state_.Fx;
        user_forces(1) = hw_vehicle_struct.command_state_.Fy;
        user_forces(2) = hw_vehicle_struct.command_state_.Fz;
        user_forces(3) = hw_vehicle_struct.command_state_.Tx;
        user_forces(4) = hw_vehicle_struct.command_state_.Ty;
        user_forces(5) = hw_vehicle_struct.command_state_.Tz;

        const double surge      = hw_vehicle_struct.current_state_.u;
        const double sway       = hw_vehicle_struct.current_state_.v;
        const double heave      = hw_vehicle_struct.current_state_.w;
        const double roll_rate  = hw_vehicle_struct.current_state_.p;
        const double pitch_rate = hw_vehicle_struct.current_state_.q;
        const double yaw_rate   = hw_vehicle_struct.current_state_.r;

        const double Fx = hw_vehicle_struct.command_state_.Fx;
        const double Fy = hw_vehicle_struct.command_state_.Fy;
        const double Fz = hw_vehicle_struct.command_state_.Fz;
        const double Tx = hw_vehicle_struct.command_state_.Tx;
        const double Ty = hw_vehicle_struct.command_state_.Ty;
        const double Tz = hw_vehicle_struct.command_state_.Tz;

        // Channel-wise absolute mechanical power
        control_power_ =
            std::abs(Fx * surge) +
            std::abs(Fy * sway) +
            std::abs(Fz * heave) +
            std::abs(Tx * roll_rate) +
            std::abs(Ty * pitch_rate) +
            std::abs(Tz * yaw_rate);

        // Accumulate energy
        control_energy_ += control_power_ * delta_seconds;

        RCLCPP_DEBUG(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                     "Got thruster commands: %f %f %f %f %f %f",
                     (double)user_forces(0),
                     (double)user_forces(1),
                     (double)user_forces(2),
                     (double)user_forces(3),
                     (double)user_forces(4),
                     (double)user_forces(5));

        // Define the 6×8 thrust configuration matrix.
        DM thrust_config = DM({{0.707, 0.707, -0.707, -0.707, 0.0, 0.0, 0.0, 0.0},
                               {-0.707, 0.707, -0.707, 0.707, 0.0, 0.0, 0.0, 0.0},
                               {0.0, 0.0, 0.0, 0.0, -1.0, 1.0, 1.0, -1.0},
                               {0.06, -0.06, 0.06, -0.06, -0.218, -0.218, 0.218, 0.218},
                               {0.06, 0.06, -0.06, -0.06, 0.12, -0.12, 0.12, -0.12},
                               {-0.1888, 0.1888, 0.1888, -0.1888, 0.0, 0.0, 0.0, 0.0}});

        std::vector<DM> inputs = {thrust_config, user_forces};
        std::vector<DM> thrust_outputs = utils_service.genForces2propThrust(inputs);
        std::vector<double> thrusts = dense_vector(thrust_outputs.at(0), 8);
        RCLCPP_DEBUG(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                     "Got thruster pwm commands: %f %f %f %f %f %f %f %f",
                     thrusts[0],
                     thrusts[1],
                     thrusts[2],
                     thrusts[3],
                     thrusts[4],
                     thrusts[5],
                     thrusts[6],
                     thrusts[7]);
        std::vector<DM> pwm_input = utils_service.from_thrust_to_pwm(thrust_outputs.at(0));
        std::vector<double> pwm_commands_from_principal_forces_moments = dense_vector(pwm_input.at(0), 8);

        if (!hw_vehicle_struct.use_pwm)
        {
            hw_vehicle_struct.hw_thrust_structs_[0].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[0];
            hw_vehicle_struct.hw_thrust_structs_[1].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[1];
            hw_vehicle_struct.hw_thrust_structs_[2].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[2];
            hw_vehicle_struct.hw_thrust_structs_[3].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[3];
            hw_vehicle_struct.hw_thrust_structs_[4].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[4];
            hw_vehicle_struct.hw_thrust_structs_[5].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[5];
            hw_vehicle_struct.hw_thrust_structs_[6].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[6];
            hw_vehicle_struct.hw_thrust_structs_[7].command_state_.command_pwm = pwm_commands_from_principal_forces_moments[7];
        }

        if (rt_override_rc_pub_ && rt_override_rc_pub_->trylock())
        {
            std::vector<double> sent_model_pwm(8, 1500.0);
            for (size_t i = 0; i < hw_vehicle_struct.hw_thrust_structs_.size(); ++i)
            {
                // Retrieve the thruster struct for brevity
                Thruster thruster = hw_vehicle_struct.hw_thrust_structs_[i];

                // Scale the command_pwm using the rc_direction.
                // For instance, if rc_direction is -1, this inverts the PWM command.

                const double command = std::isfinite(thruster.command_state_.command_pwm)
                    ? thruster.command_state_.command_pwm : 1500.0;
                float scaled_diff_pwm = (command - 1500) * thruster.rc_direction;

                float scaled_pwm = std::clamp(1500 + scaled_diff_pwm, 1100.0f, 1900.0f);

                // if (scaled_pwm != 1500) {
                // // Log both the original and scaled PWM values.
                // RCLCPP_DEBUG(
                //     rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                //     "Thruster with direction %d: original pwm = %f, scaled pwm = %f",
                //     thruster.rc_direction, thruster.command_state_.command_pwm, scaled_pwm
                // );
                // }

                // update the corresponding channel
                const int sent_pwm = static_cast<int>(scaled_pwm);
                rt_override_rc_pub_->msg_.channels[thruster.channel - 1] = sent_pwm;
                // Undo configured wiring direction to recover model convention.
                sent_model_pwm[i] = 1500.0 + (sent_pwm - 1500.0) * thruster.rc_direction;
            };

            // Retrieve the light message from the realtime buffer.
            auto light_msg_ptr_ptr = light_msg_buffer_.readFromRT();
            if (light_msg_ptr_ptr && *light_msg_ptr_ptr)
            {
                std_msgs::msg::Float32::SharedPtr light_msg_ptr = *light_msg_ptr_ptr;
                float delta_light_value = light_msg_ptr->data;
                // Update PWM values based on the current command state
                hw_vehicle_struct.light_pwm += delta_light_value;
                // RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                //             "delta_light_value: %f",
                //             delta_light_value);

                // Ensure light_pwm and camera_mountPitch_pwm stays within the range [1100, 1900]
                hw_vehicle_struct.light_pwm = std::clamp(hw_vehicle_struct.light_pwm, 1100.0, 1900.0);
                rt_override_rc_pub_->msg_.channels[hw_vehicle_struct.light1channel - 1] = static_cast<int>(hw_vehicle_struct.light_pwm);
                rt_override_rc_pub_->msg_.channels[hw_vehicle_struct.light2channel - 1] = static_cast<int>(hw_vehicle_struct.light_pwm);
            }
            // Retrieve the camera mount pitch message.
            auto cam_msg_ptr_ptr = camera_mount_pitch_msg_buffer_.readFromRT();
            if (cam_msg_ptr_ptr && *cam_msg_ptr_ptr)
            {
                std_msgs::msg::Float32::SharedPtr cam_msg_ptr = *cam_msg_ptr_ptr;
                float current_pitch = cam_msg_ptr->data;
                hw_vehicle_struct.camera_mountPitch_pwm += current_pitch;
                // RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                //             "current_pitch_value: %f",
                //             current_pitch);
                hw_vehicle_struct.camera_mountPitch_pwm = std::clamp(hw_vehicle_struct.camera_mountPitch_pwm, 1100.0, 1900.0);
                updateCameraMountPitchState();
                rt_override_rc_pub_->msg_.channels[hw_vehicle_struct.cameraMountPitch_channel - 1] = static_cast<int>(hw_vehicle_struct.camera_mountPitch_pwm);
            }

            rt_override_rc_pub_->unlockAndPublish();
            // This is modeled actuator effort, NOT measured thrust or requested force.
            const auto thrust = utils_service.pwm_to_thrusts(std::vector<DM>{DM(sent_model_pwm)});
            estimator_applied_input_ = DM::mtimes(thrust_config, DM(dense_vector(thrust[0], 8)));
        }
        return hardware_interface::return_type::OK;
    }

    void BlueRovSystemMultiInterfaceHardware::updateCameraMountPitchState()
    {
        hw_vehicle_struct.camera_mount_pitch_position =
            camera_mount_pwm_to_pitch(hw_vehicle_struct.camera_mountPitch_pwm);
    }

    void BlueRovSystemMultiInterfaceHardware::publishStaticPoseTransform()
    {
        // Capture the current time
        rclcpp::Time current_time = node_topics_interface_->now();

        // Create and send the static map transform
        geometry_msgs::msg::TransformStamped static_map_transform;

        static_map_transform.header.stamp = current_time;
        static_map_transform.header.frame_id = hw_vehicle_struct.world_frame_id;
        static_map_transform.child_frame_id = hw_vehicle_struct.map_frame_id;

        // Set translation based on current state
        static_map_transform.transform.translation.x = map_position_x;
        static_map_transform.transform.translation.y = map_position_y;
        static_map_transform.transform.translation.z = map_position_z;

        // Set rotation based on current state (quaternion)
        static_map_transform.transform.rotation.x = map_orientaion_x;
        static_map_transform.transform.rotation.y = map_orientaion_y;
        static_map_transform.transform.rotation.z = map_orientaion_z;
        static_map_transform.transform.rotation.w = map_orientaion_w;
        // Publish the static transform
        static_tf_broadcaster_->sendTransform(static_map_transform);


        RCLCPP_INFO(
            rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
            "Published static odom transform once during activation.");
    };

    void BlueRovSystemMultiInterfaceHardware::publishRealtimePoseTransform()
    {
        rclcpp::Time current_time = node_topics_interface_->now();
        if (realtime_transform_publisher_ && realtime_transform_publisher_->trylock())
        {
            auto &transforms = realtime_transform_publisher_->msg_.transforms;
            if (transforms.empty())
            {
                transforms.resize(1);
            }
            auto &StateEstimateTransform = transforms.front();
            StateEstimateTransform.header.frame_id = hw_vehicle_struct.map_frame_id;
            StateEstimateTransform.child_frame_id = hw_vehicle_struct.body_frame_id;
            StateEstimateTransform.header.stamp = current_time;
            StateEstimateTransform.transform.translation.x = hw_vehicle_struct.estimate_state_.position_x;
            StateEstimateTransform.transform.translation.y = -hw_vehicle_struct.estimate_state_.position_y;
            StateEstimateTransform.transform.translation.z = -hw_vehicle_struct.estimate_state_.position_z;

            q_orig.setW(hw_vehicle_struct.estimate_state_.orientation_w);
            q_orig.setX(hw_vehicle_struct.estimate_state_.orientation_x);
            q_orig.setY(hw_vehicle_struct.estimate_state_.orientation_y);
            q_orig.setZ(hw_vehicle_struct.estimate_state_.orientation_z);

            q_orig.normalize();

            // get roll/pitch/yaw
            double roll, pitch, yaw;
            tf2::Matrix3x3(q_orig).getRPY(roll, pitch, yaw);

            // invert yaw only
            yaw = -yaw;
            pitch = -pitch;

            // rebuild
            tf2::Quaternion q_fixed;
            q_fixed.setRPY(roll, pitch, yaw);
            q_fixed.normalize();

            StateEstimateTransform.transform.rotation.x = q_fixed.x();
            StateEstimateTransform.transform.rotation.y = q_fixed.y();
            StateEstimateTransform.transform.rotation.z = q_fixed.z();
            StateEstimateTransform.transform.rotation.w = q_fixed.w();

            // Publish the TF
            realtime_transform_publisher_->unlockAndPublish();
        }
    }
    void BlueRovSystemMultiInterfaceHardware::publishDVLVelocity(const rclcpp::Time &time)
    {
        // Attempt to acquire the lock for real-time publishing
        if (realtime_dvl_velocity_publisher_ && realtime_dvl_velocity_publisher_->trylock())
        {
            // Safely access the message within the realtime publisher
            auto &twist_msg = realtime_dvl_velocity_publisher_->msg_;
            twist_msg.header.stamp = time;
            twist_msg.header.frame_id = hw_vehicle_struct.robot_prefix + "dvl_link";

            // Assign DVL velocity data
            twist_msg.twist.twist.linear.x = dvl_valid_velocity_[0];
            twist_msg.twist.twist.linear.y = -dvl_valid_velocity_[1];
            twist_msg.twist.twist.linear.z = -dvl_valid_velocity_[2];

            // Convert 3x3 covariance to 6x6 and assign
            twist_msg.twist.covariance = dvl_ros_covariance(dvl_valid_covariance_);

            realtime_dvl_velocity_publisher_->unlockAndPublish();
            // RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Published DVL velocity with covariance.");
        }
        else
        {
            RCLCPP_WARN(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"), "Failed to acquire lock for DVL velocity publishing.");
        }
    }

    //--- Helper function: convertToBytes ---
    // Rebuilds the full MAVLink packet from the ROS message.
    std::vector<uint8_t> BlueRovSystemMultiInterfaceHardware::convertToBytes(
        const mavros_msgs::msg::Mavlink::SharedPtr &msg)
    {
        std::vector<uint8_t> buffer;
        size_t payload_octets = msg->payload64.size();

        // For MAVLink v1.0: header is 6 bytes.
        if (msg->magic == mavros_msgs::msg::Mavlink::MAVLINK_V10)
        {
            buffer.push_back(msg->magic);
            buffer.push_back(msg->len); // payload length (in bytes)
            buffer.push_back(msg->seq);
            buffer.push_back(msg->sysid);
            buffer.push_back(msg->compid);
            buffer.push_back(msg->msgid);
            for (size_t i = 0; i < payload_octets; i++)
            {
                uint64_t val = msg->payload64[i];
                for (int b = 0; b < 8; b++)
                {
                    buffer.push_back(static_cast<uint8_t>((val >> (8 * b)) & 0xFF));
                }
            }
            size_t expectedPacketSize = 6 + msg->len;
            if (buffer.size() > expectedPacketSize)
            {
                buffer.resize(expectedPacketSize);
            }
            buffer.push_back(static_cast<uint8_t>(msg->checksum & 0xFF));
            buffer.push_back(static_cast<uint8_t>((msg->checksum >> 8) & 0xFF));
        }
        // For MAVLink v2.0: header is 10 bytes.
        else
        {
            buffer.push_back(msg->magic);
            buffer.push_back(msg->len);
            buffer.push_back(msg->incompat_flags);
            buffer.push_back(msg->compat_flags);
            buffer.push_back(msg->seq);
            buffer.push_back(msg->sysid);
            buffer.push_back(msg->compid);
            buffer.push_back(msg->msgid & 0xFF);
            buffer.push_back((msg->msgid >> 8) & 0xFF);
            buffer.push_back((msg->msgid >> 16) & 0xFF);
            for (size_t i = 0; i < payload_octets; i++)
            {
                uint64_t val = msg->payload64[i];
                for (int b = 0; b < 8; b++)
                {
                    buffer.push_back(static_cast<uint8_t>((val >> (8 * b)) & 0xFF));
                }
            }
            size_t expectedPacketSize = 10 + msg->len;
            if (buffer.size() > expectedPacketSize)
            {
                buffer.resize(expectedPacketSize);
            }
            buffer.push_back(static_cast<uint8_t>(msg->checksum & 0xFF));
            buffer.push_back(static_cast<uint8_t>((msg->checksum >> 8) & 0xFF));
            for (auto byte : msg->signature)
            {
                buffer.push_back(byte);
            }
        }
        return buffer;
    }

    void BlueRovSystemMultiInterfaceHardware::light_callback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        // Write the pointer to the realtime buffer in a thread-safe, nonblocking manner.
        light_msg_buffer_.writeFromNonRT(msg);
    }

    void BlueRovSystemMultiInterfaceHardware::cameraMountPitch_callback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        camera_mount_pitch_msg_buffer_.writeFromNonRT(msg);
    }

    void BlueRovSystemMultiInterfaceHardware::configure_sensor_measurements()
    {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        surface_pressure_pa_ = node_topics_interface_->declare_parameter<double>(
            "surface_pressure_pa", 101325.0, descriptor);
        if (!std::isfinite(surface_pressure_pa_) || surface_pressure_pa_ <= 0.0)
            throw std::invalid_argument("surface_pressure_pa must be finite and positive");
        const auto variances = node_topics_interface_->declare_parameter<std::vector<double>>(
            "depth_attitude_measurement_variances", {0.01,0.005,0.005,0.005}, descriptor);
        if (variances.size() != 4 || std::any_of(variances.begin(), variances.end(),
            [](double v) { return !std::isfinite(v) || v <= 0.0; }))
            throw std::invalid_argument("depth_attitude_measurement_variances requires four positive variances");
        std::copy(variances.begin(), variances.end(), depth_attitude_variances_.begin());
        const auto vector_setting=[&](const char* name, const std::vector<double> &defaults, bool positive) {
            const auto values=node_topics_interface_->declare_parameter<std::vector<double>>(name,defaults,descriptor);
            if(values.size()!=defaults.size() || std::any_of(values.begin(),values.end(),
                [positive](double v){return !std::isfinite(v)||(positive && v<=0.);}))
                throw std::invalid_argument(std::string(name)+": invalid values");
            return values;
        };
        const auto raw_variance=vector_setting("raw_imu_measurement_variances",{1e-6,1e-6,1e-6,1e-4,1e-4,1e-4},true);
        const auto bias=vector_setting("raw_imu_bias_body",{0.,0.,0.,0.,0.,0.},false);
        const auto intensity=vector_setting("ekf_wrench_process_intensities",{7e-4,7e-4,7e-4,7e-4,7e-4,7e-4},true);
        std::copy(raw_variance.begin(),raw_variance.end(),raw_imu_variance_.begin());
        std::copy(bias.begin(),bias.end(),raw_imu_bias_.begin());
        std::copy(intensity.begin(),intensity.end(),wrench_intensity_.begin());
        const auto full_wrench=node_topics_interface_->declare_parameter<std::vector<double>>(
            "ekf_wrench_process_covariance",std::vector<double>{},descriptor);
        wrench_covariance_=casadi_reach_alpha_5::wrench_process_covariance(full_wrench,intensity);
        const bool adapt_noise=node_topics_interface_->declare_parameter<bool>(
            "ekf_adapt_wrench_process_noise",false,descriptor);
        if(adapt_noise && !full_wrench.empty())
            throw std::invalid_argument("ekf_adapt_wrench_process_noise does not support a full covariance override");
        VehicleDisturbanceNoiseAdaptation::Density configured_noise{};
        for(int i=0;i<6;++i) configured_noise[i]=double(wrench_covariance_(i,i));
        noise_adaptation_.configure(configured_noise,adapt_noise
            ? std::string("libdisturbanceEKF_next.so") : std::string());

        sensor_gravity_=node_topics_interface_->declare_parameter<double>("sensor_gravity",9.80665,descriptor);
        if(!std::isfinite(sensor_gravity_)||sensor_gravity_<=0.)
            throw std::invalid_argument("sensor_gravity must be finite and positive");
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
            "Surface pressure reference %.2f Pa; set from a surface Bar30 measurement, never auto-zero underwater", surface_pressure_pa_);
        if (surface_pressure_pa_ == 101325.0)
            RCLCPP_WARN(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                "Standard atmosphere reference selected; this is not a measured surface calibration");
    }

    void BlueRovSystemMultiInterfaceHardware::receive_dvl_velocity(
        const blue::dynamics::DVLVelocityMessage &message,
        std::chrono::steady_clock::time_point received)
    {
        // April 2025 contract: copy every decoded velocity packet, including
        // invalid pings and a restarted device clock. Metadata is diagnostic.
        last_dvl_stamp_ = message.time_of_validity;
        auto &raw = hw_vehicle_struct.dvl_state;
        raw.altitude=message.altitude; raw.fom=message.fom; raw.format=message.format;
        raw.status=message.status; raw.time=message.time; raw.covariance=message.covariance;
        raw.time_of_transmission=message.time_of_transmission; raw.time_of_validity=message.time_of_validity;
        raw.transducers=message.transducers; raw.type=message.type;
        raw.velocity_valid=message.velocity_valid;
        raw.vx=message.vx; raw.vy=message.vy; raw.vz=message.vz;
        dvl_valid_velocity_={message.vx,message.vy,message.vz};
        dvl_valid_covariance_=message.covariance;
        dvl_received_=received;
        estimator_dvl_new_=true;
        new_dvl_data_available_=true;
    }

    void BlueRovSystemMultiInterfaceHardware::receive_raw_imu(const sensor_msgs::msg::Imu &message)
    {
        std::lock_guard<std::mutex> lock(imu_mutex_);
        const int64_t stamp=rclcpp::Time(message.header.stamp).nanoseconds();
        if(stamp<=0 || stamp<=last_raw_imu_stamp_) return;
        // MAVROS rotates aircraft FRD into base_link FLU. A differently oriented
        // frame requires an explicit transform, not an implicit sign assumption.
        if(message.header.frame_id!="base_link" && message.header.frame_id!=hw_vehicle_struct.body_frame_id) return;
        last_raw_imu_stamp_=stamp;
        raw_imu_received_=std::chrono::steady_clock::now();
        const std::array<double,6> values{message.angular_velocity.x,-message.angular_velocity.y,
            -message.angular_velocity.z,message.linear_acceleration.x,
            -message.linear_acceleration.y,-message.linear_acceleration.z};
        const std::array<bool,2> available{message.angular_velocity_covariance[0]>=0.,
                                          message.linear_acceleration_covariance[0]>=0.};
        for(int group=0;group<2;++group) {
            bool valid=available[group];
            for(int i=3*group;i<3*group+3;++i) valid=valid&&std::isfinite(values[i]);
            raw_imu_available_[group]=valid;
            for(int i=3*group;i<3*group+3;++i) {
                raw_imu_new_[i]=valid?1.:0.;
                if(valid) raw_imu_measurement_[i]=values[i]-raw_imu_bias_[i];
            }
        }
    }

    bool BlueRovSystemMultiInterfaceHardware::update_dvl_measurement_covariance()
    {
        // Rotate covariance with the same cached URDF rotation as the velocity.
        Eigen::Matrix3d covariance;
        for (int i=0; i<3; ++i)
            for (int j=0; j<3; ++j)
                covariance(i,j) = dvl_valid_covariance_.data[3*i+j];
        if (!dvl_valid_covariance_.valid_velocity_covariance()) return false;
        covariance = ((covariance + covariance.transpose())*0.5).eval();
        covariance = (sensor_mounts_.dvl_to_body * covariance * sensor_mounts_.dvl_to_body.transpose()).eval();
        for (int i=0; i<3; ++i)
            for (int j=0; j<3; ++j) R_(4+i,4+j) = covariance(i,j);
        return true;
    }

    double BlueRovSystemMultiInterfaceHardware::pressureToDepth(double press_abs_hpa, double water_density)
    {
        // Convert hPa to Pa
        const double press_abs_pa = press_abs_hpa * 100.0;

        if (!std::isfinite(press_abs_hpa) || !std::isfinite(water_density) || water_density <= 0.0)
            throw std::invalid_argument("pressure/depth conversion requires finite pressure and positive density");

        // Compute the overpressure relative to surface
        const double delta_p = press_abs_pa - surface_pressure_pa_;

        // Standard gravitational acceleration (m/s^2)
        const double g = 9.80665;

        // Depth in meters
        const double depth = delta_p / (water_density * g);

        return depth;
    }

    void BlueRovSystemMultiInterfaceHardware::mavlink_data_handler(
        const mavros_msgs::msg::Mavlink::SharedPtr mavros_data)
    {
        // 1. Convert ROS mavlink msg into raw bytes
        std::vector<uint8_t> packet = convertToBytes(mavros_data);

        mavlink_message_t parsed_msg;
        mavlink_status_t status;
        std::memset(&status, 0, sizeof(status));

        bool any_parsed = false;

        // 2. Parse each byte in the buffer
        for (size_t i = 0; i < packet.size(); i++)
        {
            if (mavlink_parse_char(MAVLINK_COMM_0, packet[i], &parsed_msg, &status))
            {
                any_parsed = true;
                RCLCPP_DEBUG(
                    rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "Parsed MAVLink msg: id=%d, len=%d",
                    parsed_msg.msgid, parsed_msg.len);

                // 3. Handle specific message IDs
                switch (parsed_msg.msgid)
                {
                case MAVLINK_MSG_ID_SCALED_PRESSURE:
                {
                    mavlink_scaled_pressure_t sp{};
                    mavlink_msg_scaled_pressure_decode(&parsed_msg, &sp);

                    RCLCPP_DEBUG(
                        rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                        "SCALED_PRESSURE: time_boot_ms=%d, press_abs=%.2f, press_diff=%.2f",
                        sp.time_boot_ms, sp.press_abs, sp.press_diff);

                    // currently not in use
                    break;
                }

                case MAVLINK_MSG_ID_SCALED_PRESSURE2:
                {
                    mavlink_scaled_pressure2_t sp2{};
                    mavlink_msg_scaled_pressure2_decode(&parsed_msg, &sp2);

                    // Acquire lock before modifying shared data
                    {
                        std::lock_guard<std::mutex> lock(mavlink_mutex_);
                        if (sp2.time_boot_ms <= last_pressure_stamp_ || !std::isfinite(sp2.press_abs)) break;
                        last_pressure_stamp_ = sp2.time_boot_ms;
                        pressure_received_ = std::chrono::steady_clock::now();
                        pressure_new_ = true;
                        hw_vehicle_struct.depth_from_pressure2 = pressureToDepth(sp2.press_abs, hw_vehicle_struct.water_density);
                    }

                    RCLCPP_DEBUG(
                        rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                        "SCALED_PRESSURE2: time_boot_ms=%d, press_abs=%.2f, calculated depth=%.2f",
                        sp2.time_boot_ms, sp2.press_abs, hw_vehicle_struct.depth_from_pressure2);
                    break;
                }

                default:
                    // Other messages can be handled or simply ignored
                    break;
                } // end switch
            }
        } // end for

        // 4. If no messages were successfully parsed, optionally log an error
        if (!any_parsed)
        {
            RCLCPP_DEBUG(
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                "No MAVLink messages parsed in this packet!");
        }
    }

    // Convert 3x3 covariance to 6x6 format
    std::array<double, 36> BlueRovSystemMultiInterfaceHardware::dvl_ros_covariance(const blue::dynamics::Covariance &linear_cov)
    {
        // Native sensor FRD -> declared ROS sensor FLU, including cross terms.
        constexpr double signs[3] = {1.0, -1.0, -1.0};
        std::array<double, 36> full_covariance = {0.0};
        for (size_t i = 0; i < 3; ++i)
        {
            for (size_t j = 0; j < 3; ++j)
            {
                full_covariance[i * 6 + j] = signs[i] * signs[j] * linear_cov.data[i * 3 + j];
            }
        }
        return full_covariance;
    }

    ros2_control_blue_reach_5::BlueRovSystemMultiInterfaceHardware::~BlueRovSystemMultiInterfaceHardware()
    {
        stop_background_work();
    }

    bool BlueRovSystemMultiInterfaceHardware::stop_thrusters()
    {
        // Lifecycle callbacks run outside the realtime write loop. Join its publisher
        // first so a queued motion command cannot be sent after the neutral command.
        rt_override_rc_pub_.reset();
        if (use_disturbance_ekf_) noise_adaptation_.reset(use_disturbance_ekf_ ? Q_ : ekf_process_covariance_);
        navigation_sensors_valid_ = false;
        navigation_validity_.fill(0.0);
        estimator_valid_ = 0.0;
        estimator_initialized_ = false;
        if (!override_rc_pub_)
        {
            RCLCPP_ERROR(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                         "Cannot publish neutral thruster command: publisher unavailable");
            return false;
        }
        try
        {
            mavros_msgs::msg::OverrideRCIn neutral;
            neutral.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_NOCHANGE);
            for (const auto &thruster : hw_vehicle_struct.hw_thrust_structs_)
            {
                neutral.channels.at(thruster.channel - 1) = thruster.neutral_pwm;
            }
            override_rc_pub_->publish(neutral);
            estimator_applied_input_ = casadi::DM::zeros(6,1);
            return true;
        }
        catch (const std::exception &error)
        {
            RCLCPP_ERROR(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                         "Cannot publish neutral thruster command: %s", error.what());
            return false;
        }
    }

    hardware_interface::CallbackReturn BlueRovSystemMultiInterfaceHardware::on_cleanup(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        stop_background_work();
        tfListener_.reset();
        tfBuffer_.reset();
        RCLCPP_INFO(rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                    "Cleaned up executor and spin thread.");
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    void BlueRovSystemMultiInterfaceHardware::stop_background_work() noexcept
    {
        noise_adaptation_.stop();
        try
        {
            if (use_dvl_)
            {
                dvl_driver_.stop();
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN(
                rclcpp::get_logger("BlueRovSystemMultiInterfaceHardware"),
                "Exception while stopping DVL driver: %s", e.what());
        }

        if (executor_)
        {
            executor_->cancel();
        }
        if (spin_thread_.joinable())
        {
            spin_thread_.join();
        }
        active_model_endpoint_.stop();
        node_topics_interface_.reset();
        executor_.reset();
    }


    void BlueRovSystemMultiInterfaceHardware::apply_active_model(const msg::ActiveModel &model)
    {
        const bool next_ekf=model.state_estimator=="disturbance_ekf";
        calibrated_estimator_parameters_.assign(model.vehicle_parameters.begin(),model.vehicle_parameters.end());
        estimator_nominal_parameters_=casadi::DM(calibrated_estimator_parameters_);
        std::copy(calibrated_estimator_parameters_.begin(),calibrated_estimator_parameters_.end(),estimator_model_readback_.begin());
        handover_vehicle_model(use_disturbance_ekf_,next_ekf,x_est_,P_est_);
        use_disturbance_ekf_=next_ekf;
        Q_=next_ekf?ekf_process_covariance_:kinematic_vehicle_process_covariance();
        R_=next_ekf?ekf_measurement_covariance_:kinematic_vehicle_measurement_covariance();
        noise_adaptation_.reset(use_disturbance_ekf_ ? Q_ : ekf_process_covariance_);
        estimated_disturbance_.fill(0.);estimator_valid_=0.;
        disturbance_metadata_.reset();

    }
} // namespace ros2_control_blue_reach_5

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
    ros2_control_blue_reach_5::BlueRovSystemMultiInterfaceHardware,
    hardware_interface::SystemInterface)
