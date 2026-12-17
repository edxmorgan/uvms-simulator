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

#ifndef ROS2_CONTROL_BLUE_REACH_5__SIM_REACH_SYSTEM_MULTI_INTERFACE_HPP_
#define ROS2_CONTROL_BLUE_REACH_5__SIM_REACH_SYSTEM_MULTI_INTERFACE_HPP_

#include <array>
#include "ros2_control_blue_reach_5/disturbance_state_metadata.hpp"
#include "ros2_control_blue_reach_5/arm_identification_sample.hpp"
#include "ros2_control_blue_reach_5/identified_arm_model.hpp"
#include "ros2_control_blue_reach_5/msg/arm_identification.hpp"
#include "ros2_control_blue_reach_5/disturbance_receiver.hpp"
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "ros2_control_blue_reach_5/srv/reset_sim_uvms.hpp"
#include "ros2_control_blue_reach_5/srv/set_sim_dynamics.hpp"
#include "ros2_control_blue_reach_5/srv/get_sim_dynamics.hpp"
#include "ros2_control_blue_reach_5/visibility_control.h"

#include "ros2_control_blue_reach_5/driver.hpp"
#include "ros2_control_blue_reach_5/packet.hpp"
#include "ros2_control_blue_reach_5/state.hpp"
#include "ros2_control_blue_reach_5/custom_hardware_interface_type_values.hpp"
#include "ros2_control_blue_reach_5/utils.hpp"

#include <casadi/casadi.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <realtime_tools/realtime_publisher.hpp>

namespace ros2_control_blue_reach_5
{
    using tf = tf2_msgs::msg::TFMessage;
    class SimReachSystemMultiInterfaceHardware : public hardware_interface::SystemInterface
    {

    public:
        RCLCPP_SHARED_PTR_DEFINITIONS(SimReachSystemMultiInterfaceHardware);

        ROS2_CONTROL_BLUE_REACH_5_PUBLIC
        ~SimReachSystemMultiInterfaceHardware() override;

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
        hardware_interface::return_type prepare_command_mode_switch(
            const std::vector<std::string> &start_interfaces,
            const std::vector<std::string> &stop_interfaces) override;

        // ROS2_CONTROL_BLUE_REACH_5_PUBLIC
        // hardware_interface::return_type perform_command_mode_switch(
        //     const std::vector<std::string> &start_interfaces,
        //     const std::vector<std::string> &stop_interfaces) override;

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
        friend struct ArmEstimatorTestAccess;
        bool disturbance_estimator_enabled_{false};
        bool select_state_estimator();
        uvms::arm_identification::Sample identification_sample_;
        using ArmIdentification=ros2_control_blue_reach_5::msg::ArmIdentification;
        void receive_identified_model(const ArmIdentification &message);
        void apply_identified_models();
        void clear_identified_model(int subsystem);
        void reset_identified_models();
        std::array<std::optional<ArmIdentification>,2> pending_identified_models_;
        std::array<rclcpp::Subscription<ArmIdentification>::SharedPtr,2> identification_subscriptions_;
        std::array<std::chrono::steady_clock::time_point,2> identified_model_received_{};
        std::array<double,6> identification_ack_{0,-1,-1,0,-1,-1};
        std::array<double,3> gripper_model_readback_{300,400,0};
        std::array<uint64_t,2> identification_epoch_seen_{};
        std::array<int64_t,2> identification_stamp_seen_{};
        rclcpp::Time identified_model_reset_stamp_{0,0,RCL_ROS_TIME};
        uvms::arm_identification::GripperObserver gripper_observer_;
        double gripper_applied_input_=0;

        void reset_joint_simulation_state();
        void reset_joint_simulation_state(
            const ros2_control_blue_reach_5::srv::ResetSimUvms::Request &request);
        void reset_joint_estimators();
        void seed_joint_estimator_from_state(std::size_t index, const Joint::State &state);
        void apply_pending_reset_request();
        void stop_ros_interfaces() noexcept;
        void publishRealtimeTransforms();

        double payload_mass = 0;
        double payload_Ixx = 0;
        double payload_Iyy = 0;
        double payload_Izz = 0;
        double gravity_ = 0;
        std::vector<casadi::DM> manipulator_parameters_;
        double joint_lock_on_deadband_{0.05};
        double joint_lock_off_deadband_{0.10};
        double baumgarte_alpha_{200.0};
        double endeffector_mass_{300.0};
        double endeffector_damping_{400.0};
        double endeffector_stiffness_{0.0};

        std::string system_name;

        // Store the state & commands for the robot joints
        std::vector<Joint> hw_joint_struct_;

        std::string robot_prefix;
        
         // One EKF per joint
        std::vector<casadi::DM> x_est_list_;             // each is 3x1
        std::vector<casadi::DM> P_est_list_;             // each is 3x3
        std::vector<casadi::DM> Q_list_;                 // each is 3x3
        std::vector<casadi::DM> R_list_;                 // each is 2x2
        std::vector<std::array<double, 3>> P_diag_list_; // cached diagonals for quick inspection

        // Four dynamic joints, ordered e/d/c/b: [q(4), dq(4), torque disturbance(4)].
        // The independent gripper retains its existing acceleration filter.
        casadi::DM arm_x_est_, arm_P_est_, arm_Q_, arm_R_;
        std::vector<double> calibrated_arm_model_, calibrated_gripper_model_;
        casadi::DM estimator_applied_input_, estimator_nominal_parameters_;
        casadi::DM estimator_completed_lock_mask_;
        casadi::DM estimator_lower_limits_, estimator_upper_limits_, estimator_completed_contact_;
        std::array<double, 4> estimator_joint_at_limit_{};
        std::array<double, 4> estimator_disturbance_observable_{};
        double estimator_completed_lock_alpha_{200.0};
        std::array<double, 4> estimator_joint_locked_{};
        std::array<double, 4> estimated_disturbance_{};
        std::array<double, 4> disturbance_variance_{};
        std::array<double, 16> disturbance_covariance_{};
        DisturbanceStateMetadata<4> disturbance_metadata_; // row-major arm edcb
        std::array<double, 81> estimator_model_readback_{};
        double estimator_step_{0.0};
        double estimator_valid_{0.0};
        int64_t estimator_completed_time_ns_{0};
        double estimator_completed_dt_{0.0};

        std::shared_ptr<rclcpp::Node> node_frames_interface_;
        ActiveModelEndpoint active_model_endpoint_;
        void apply_active_model(const msg::ActiveModel &model);
        std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
        std::thread spin_thread_;
        std::mutex simulation_state_mutex_;
        std::shared_ptr<DisturbanceReceiver> disturbance_receiver_;
        // Completed integration-step identity; reset changes generation.
        double sim_step_ = 0.0;
        double sim_generation_ = 0.0;
        std::mutex reset_request_mutex_;
        std::condition_variable reset_applied_cv_;
        std::optional<ros2_control_blue_reach_5::srv::ResetSimUvms::Request> pending_reset_request_;
        std::uint64_t reset_request_sequence_{0};
        std::uint64_t reset_applied_sequence_{0};
        std::uint64_t reset_failed_sequence_{0};
        std::string reset_failure_message_;

        rclcpp::Publisher<tf>::SharedPtr frame_transform_publisher_;
        std::shared_ptr<realtime_tools::RealtimePublisher<tf>> realtime_frame_transform_publisher_;
        rclcpp::Service<ros2_control_blue_reach_5::srv::ResetSimUvms>::SharedPtr reset_service_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_service_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_service_;
        rclcpp::Service<ros2_control_blue_reach_5::srv::SetSimDynamics>::SharedPtr dynamics_service_;
        rclcpp::Service<ros2_control_blue_reach_5::srv::GetSimDynamics>::SharedPtr dynamics_readback_service_;

        double delta_seconds{0.0};
        double time_seconds{0.0};
        bool commands_held_{false};
        bool dynamics_paused_{false};
        bool use_coupled_dynamics_{false};

        std::vector<bool>   is_locked_;
        bool arm_joint_locks_enabled_{true};
        void update_joint_locks();
        void apply_motor_lock();
        std::vector<double> on_db_;
        std::vector<double> off_db_;
        std::vector<double>  s_lock_current;

        std::vector<casadi::DM> arm_state;
        std::vector<casadi::DM> arm_torques;

        std::vector<DM> arm_simulate_argument;
        std::vector<DM> simulate_joint_lock_argument;
        std::vector<DM> joint_lock_sim;
        std::vector<DM> arm_sim;
        std::vector<double> arm_next_states;
        

        // cache FK outputs computed in read
        std::vector<casadi::DM> T_i_;
        std::vector<casadi::DM> T_com_i_;

        // Store the utils function for the robot joints
        casadi_reach_alpha_5::Utils utils_service;

        double control_power_{0.0};
        double control_energy_{0.0};
    };

} // namespace ros2_control_blue_reach_5
#endif // ROS2_CONTROL_BLUE_REACH_5__SIM_REACH_SYSTEM_MULTI_INTERFACE_HPP_
