#include "ros2_control_blue_reach_5/active_model.hpp"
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

#ifndef ROS2_CONTROL_BLUE_REACH_5__REACH_SYSTEM_MULTI_INTERFACE_HPP_
#define ROS2_CONTROL_BLUE_REACH_5__REACH_SYSTEM_MULTI_INTERFACE_HPP_

#include <chrono>
#include "ros2_control_blue_reach_5/disturbance_state_metadata.hpp"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include <atomic>
#include <mutex>
#include <thread>
#include <random>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "ros2_control_blue_reach_5/visibility_control.h"

#include "ros2_control_blue_reach_5/driver.hpp"
#include <optional>
#include "ros2_control_blue_reach_5/serial_budget.hpp"
#include "ros2_control_blue_reach_5/command_safety.hpp"
#include "ros2_control_blue_reach_5/hardware_arm_observer.hpp"
#include "ros2_control_blue_reach_5/hardware_arm_identification.hpp"
#include "ros2_control_blue_reach_5/packet.hpp"
#include "ros2_control_blue_reach_5/joint.hpp"
#include "ros2_control_blue_reach_5/state.hpp"
#include "ros2_control_blue_reach_5/utils.hpp"
#include "ros2_control_blue_reach_5/custom_hardware_interface_type_values.hpp"
#include "ros2_control_blue_reach_5/srv/set_sim_dynamics.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include <casadi/casadi.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace ros2_control_blue_reach_5
{
  using tf = tf2_msgs::msg::TFMessage;
  using RefType = std_msgs::msg::Float64MultiArray;
  class ReachSystemMultiInterfaceHardware : public hardware_interface::SystemInterface
  {

    struct Config
    {
      // Parameters for the RRBot simulation
      std::string serial_port_;
      int state_update_freq_;
    };

  public:
    RCLCPP_SHARED_PTR_DEFINITIONS(ReachSystemMultiInterfaceHardware);

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    ~ReachSystemMultiInterfaceHardware() override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State &previous_state) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State &previous_state) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State &previous_state) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State &previous_state) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::return_type prepare_command_mode_switch(
        const std::vector<std::string> &start_interfaces,
        const std::vector<std::string> &stop_interfaces) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::return_type perform_command_mode_switch(
        const std::vector<std::string> &start_interfaces,
        const std::vector<std::string> &stop_interfaces) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &previous_state) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &previous_state) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::return_type read(
        const rclcpp::Time &time, const rclcpp::Duration &period) override;

    ROS2_CONTROL_BLUE_REACH_5_PUBLIC
    hardware_interface::return_type write(
        const rclcpp::Time &time, const rclcpp::Duration &period) override;

  private:
    friend struct ReachLifecycleTestAccess;
    bool disturbance_estimator_enabled_{false};
    bool select_state_estimator();
    // ReachComms comms_;
    Config cfg_;
    SerialBudget serial_budget_;
    std::vector<std::string> joint_names_;
    std::vector<std::string> claimed_modes_;
    std::vector<JointFeedbackClock> feedback_clocks_;
    bool command_fault_{false};
    bool feedback_dropout_{false};
    HardwareArmObserver arm_observer_;
        DisturbanceStateMetadata<4> disturbance_metadata_;
    std::unique_ptr<HardwareArmObserverWorker> arm_observer_worker_;
    uvms::arm_identification::HardwareMeasurements identification_;
    uvms::arm_identification::Sample identification_snapshot_;

    enum class mode_level_t
    {
      MODE_STANDBY,
      MODE_DISABLE,
      MODE_POSITION,
      MODE_VELOCITY,
      MODE_CURRENT,
      MODE_EFFORT,
      MODE_CARTESIAN
    };

    // Active control mode for each actuator
    std::vector<mode_level_t> control_level_;

    // Store the state & commands for the robot joints
    std::vector<Joint> hw_joint_struct_;
    double payload_mass = 0;
    double payload_Ixx = 0;
    double payload_Iyy = 0;
    double payload_Izz = 0;
    double gravity_ = 0;

    std::string system_name;


    double delta_seconds;
    double time_seconds;

    std::string robot_prefix;

    // One EKF per joint
    std::vector<JointMeasurementCursor> measurement_cursors_;
    std::vector<casadi::DM> x_est_list_;             // each is 3x1
    std::vector<casadi::DM> P_est_list_;             // each is 3x3
    std::vector<casadi::DM> Q_list_;                 // each is 3x3
    std::vector<casadi::DM> R_list_;                 // each is 2x2
    std::vector<std::array<double, 3>> P_diag_list_; // cached diagonals for quick inspection

    std::shared_ptr<rclcpp::Node> node_frames_interface_;
        ActiveModelEndpoint active_model_endpoint_;
        void apply_active_model(const msg::ActiveModel &model);
        std::vector<double> active_arm_model_;
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::thread spin_thread_;

    rclcpp::Publisher<tf>::SharedPtr frame_transform_publisher_;
    std::shared_ptr<realtime_tools::RealtimePublisher<tf>> realtime_frame_transform_publisher_;
    rclcpp::Service<ros2_control_blue_reach_5::srv::SetSimDynamics>::SharedPtr dynamics_service_;

    // cache FK outputs computed in read
    std::array<double, 4> kinematics_position_{};
    bool kinematics_valid_ = false;
    std::vector<casadi::DM> T_i_;
    std::vector<casadi::DM> T_com_i_;

    // Store the utils function for the robot joints
    casadi_reach_alpha_5::Utils utils_service;

    /**
     * @brief Write the current position of the robot received from the serial client to the
     * respective asynchronous vector.
     *
     * @param packet The position packet that signaled the callback.
     */
    void updatePositionCb(const alpha::driver::Packet &packet, std::vector<Joint> &hw_joint_structs_ref);

    /**
     * @brief Write the current velocity of the robot received from the serial client to the
     * respective asynchronous vector.
     *
     * @param packet The velocity packet that signaled the callback.
     */
    void updateVelocityCb(const alpha::driver::Packet &packet, std::vector<Joint> &hw_joint_structs_ref);

    /**
     * @brief Asynchronously read the current state of the robot by polling the robot serial
     * interface.
     *
     * @param freq The frequency (Hz) that the interface should poll the current robot state at.
     */

    void updateCurrentCb(const alpha::driver::Packet &packet, std::vector<Joint> &hw_joint_structs_ref);

    /**
     * @brief Asynchronously read the current state of the robot by polling the robot serial
     * interface.
     *
     * @param freq The frequency (Hz) that the interface should poll the current robot state at.
     */

    struct JointOutput {
      mode_level_t mode{mode_level_t::MODE_DISABLE};
      alpha::driver::DeviceId device{};
      double value{};
    };
    using OutputBatch = std::array<JointOutput, 5>;
    struct PendingOutput {
      OutputBatch joints;
      uint64_t generation;
    };
    struct ModeTransition {
      std::array<bool, 5> changed{};
      std::array<alpha::driver::DeviceId, 5> devices{};
      uint64_t generation{};
    };
    std::mutex mailbox_mutex_;
    std::optional<PendingOutput> pending_output_;
    std::optional<ModeTransition> pending_transition_;
    std::atomic<uint64_t> output_generation_{0};
    std::atomic<bool> mode_transition_pending_{false};
    SerialBudget::Clock::time_point output_stamp_{};
    void submit_output(const OutputBatch &output);
    // Lifecycle transitions serialize with worker dispatch, never with write().
    std::mutex dispatch_mutex_;
    std::atomic<bool> inhibit_motion_{false};
    void clear_pending_output();
    void send_pending_output();
    void send_pending_transition();
    void send_requested_disable();
    std::atomic<bool> disable_requested_{false};
    std::atomic<bool> disable_completed_{true};
    void pollState(int freq);
    void stop_background_work() noexcept;

    // Driver things
    alpha::driver::Driver driver_;
    std::thread state_request_worker_;
    std::atomic<bool> running_{false};
    bool driver_started_{false};
    bool feedback_callbacks_registered_{false};

    std::mutex access_async_states_;

    double control_power_{0.0};
    double control_energy_{0.0};
  };

} // namespace ros2_control_blue_reach_5
#endif // ROS2_CONTROL_BLUE_REACH_5__REACH_SYSTEM_MULTI_INTERFACE_HPP_
