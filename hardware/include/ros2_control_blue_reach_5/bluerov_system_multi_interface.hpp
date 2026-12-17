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

#ifndef ROS2_CONTROL_BLUE_REACH_5__BLUEROV_SYSTEM_MULTI_INTERFACE_HPP_
#define ROS2_CONTROL_BLUE_REACH_5__BLUEROV_SYSTEM_MULTI_INTERFACE_HPP_

#include "ros2_control_blue_reach_5/vehicle_sensor_mounts.hpp"
#include "ros2_control_blue_reach_5/vehicle_disturbance_noise_adaptation.hpp"
#include <atomic>
#include <chrono>
#include "ros2_control_blue_reach_5/disturbance_state_metadata.hpp"
#include "ros2_control_blue_reach_5/identification_sample.hpp"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <thread>

#include "rclcpp/subscription.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "ros2_control_blue_reach_5/visibility_control.h"
#include "mavros_msgs/msg/override_rc_in.hpp"
#include "ros2_control_blue_reach_5/state.hpp"
#include "ros2_control_blue_reach_5/custom_hardware_interface_type_values.hpp"
#include "ros2_control_blue_reach_5/utils.hpp"

#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "std_msgs/msg/float32.hpp"
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Quaternion.h>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include "ros2_control_blue_reach_5/dvldriver.hpp"

#include <sensor_msgs/msg/imu.hpp>
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <mutex>
#include "tf2_ros/static_transform_broadcaster.h"
#include <casadi/casadi.hpp>

#include <mavlink/v2.0/common/mavlink.h>
#include "mavros_msgs/msg/mavlink.hpp"

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace ros2_control_blue_reach_5
{

    class BlueRovSystemMultiInterfaceHardware : public hardware_interface::SystemInterface
    {

    public:
        ~BlueRovSystemMultiInterfaceHardware() override;
        RCLCPP_SHARED_PTR_DEFINITIONS(BlueRovSystemMultiInterfaceHardware);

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
        friend struct HardwareEstimatorTestAccess;
        void reset_navigation_prior();
        void stop_background_work() noexcept;
        void light_callback(const std_msgs::msg::Float32::SharedPtr msg);
        void cameraMountPitch_callback(const std_msgs::msg::Float32::SharedPtr msg);
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr light_subscriber_;
        realtime_tools::RealtimeBuffer<std_msgs::msg::Float32::SharedPtr> light_msg_buffer_;

        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr camera_mount_pitch_subscriber_;
        realtime_tools::RealtimeBuffer<std_msgs::msg::Float32::SharedPtr> camera_mount_pitch_msg_buffer_;

        // --- Declaration of the helper function to rebuild the full MAVLink packet ---
        static std::vector<uint8_t> convertToBytes(const mavros_msgs::msg::Mavlink::SharedPtr &msg);

        // Callback for MAVLink subscription.
        void mavlink_data_handler(const mavros_msgs::msg::Mavlink::SharedPtr mavros_data);

        // (Other private members omitted for brevity)

        // Example: subscription for MAVLink messages.
        rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr mavlink_sub_;

        double pressureToDepth(double press_abs_hpa, double water_density);
        void configure_sensor_measurements();
        bool update_dvl_measurement_covariance();
        void receive_raw_imu(const sensor_msgs::msg::Imu &message);
        // Caller holds dvl_data_mutex_; only accepted measurements renew age.
        void receive_dvl_velocity(const blue::dynamics::DVLVelocityMessage &message,
            std::chrono::steady_clock::time_point received = std::chrono::steady_clock::now());
        casadi::Function sensor_correct_, sensor_model_;
        casadi::DM sensor_R_ = casadi::DM::eye(13);
        VehicleSensorMounts sensor_mounts_;
        casadi::DM sensor_offsets_ = casadi::DM::zeros(9,1);
        std::array<double,6> raw_imu_measurement_{}, raw_imu_new_{}, raw_imu_bias_{};
        std::array<double,6> raw_imu_variance_{1e-6,1e-6,1e-6,1e-4,1e-4,1e-4};
        casadi::DM wrench_covariance_=casadi::DM::eye(6)*7e-4;
        std::array<double,6> wrench_intensity_{7e-4,7e-4,7e-4,7e-4,7e-4,7e-4};
        double sensor_gravity_=9.80665;
        std::array<bool,2> raw_imu_available_{};
        int64_t last_raw_imu_stamp_=-1;
        std::chrono::steady_clock::time_point raw_imu_received_{};
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr raw_imu_subscriber_;
        double surface_pressure_pa_{101325.0};
        std::array<double, 4> depth_attitude_variances_{0.01, 0.005, 0.005, 0.005};

        // Store the utils function for the robot joints
        casadi_reach_alpha_5::Utils utils_service;

        // Store the state & commands for the robot vehicle
        blue::dynamics::Vehicle hw_vehicle_struct;
        std::string system_name;

        double map_position_x, map_position_y, map_position_z;
        double map_orientaion_w, map_orientaion_x, map_orientaion_y, map_orientaion_z;

        using tf = tf2_msgs::msg::TFMessage;

        tf2::Quaternion q_orig, q_rot, q_new;

        std::shared_ptr<rclcpp::Publisher<tf>> transform_publisher_;
        std::shared_ptr<realtime_tools::RealtimePublisher<tf>>
            realtime_transform_publisher_;

        std::shared_ptr<rclcpp::Publisher<mavros_msgs::msg::OverrideRCIn>> override_rc_pub_;
        std::unique_ptr<realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>> rt_override_rc_pub_;

        std::shared_ptr<rclcpp::Client<rcl_interfaces::srv::SetParameters>> set_params_client_;

        void publishStaticPoseTransform();
        void publishRealtimePoseTransform();
        void updateCameraMountPitchState();

        std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

        bool stop_thrusters();
        void publishDVLVelocity(const rclcpp::Time &time);
        std::array<double, 36> dvl_ros_covariance(const blue::dynamics::Covariance &linear_cov);

        double delta_seconds;
        double time_seconds;

        // --- Kalman Filter state variables ---
        casadi::DM x_est_; // [pose(6), body velocity(6), body disturbance wrench(6)]
        casadi::DM P_est_; // 18x18 covariance
        casadi::DM Q_;     // Process noise
        casadi::DM R_;     // Measurement noise
        double P_diag_[18];
        std::array<double,36> disturbance_covariance_{};
        DisturbanceStateMetadata<6> disturbance_metadata_;

        // DVL driver instance
        a50dvl::driver::DVLDriver dvl_driver_;
        bool use_dvl_ = false;
        bool manual_control_ = false;
        bool navigation_sensors_valid_ = false;
        // Measurement availability and numerical navigation health are separate
        // from disturbance-observer eligibility and command transport.
        std::array<double, 4> navigation_validity_{};
        std::string dvl_host_ = "192.168.2.95";
        int dvl_port_ = 16171;

        // Mutex to protect DVL data
        std::mutex dvl_data_mutex_;

        blue::dynamics::DVLMessage dvl_msg;
        blue::dynamics::DVLVelocityMessage dv_vel;
        blue::dynamics::DVLPoseMessage dvl_pose;

        std::shared_ptr<rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>> dvl_velocity_publisher_;
        std::shared_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::TwistWithCovarianceStamped>>
            realtime_dvl_velocity_publisher_;

        // Add a flag for data readiness (in the header file)
        bool new_dvl_data_available_ = false;

        // Subscriber for MAVROS IMU data
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
        bool imu_new_msg_ = false;

        // Use the base class
        std::shared_ptr<rclcpp::Executor> executor_;

        std::thread spin_thread_;
        std::shared_ptr<rclcpp::Node> node_topics_interface_;
        ActiveModelEndpoint active_model_endpoint_;
        void apply_active_model(const msg::ActiveModel &model);
        casadi::DM ekf_process_covariance_, ekf_measurement_covariance_;

        // Mutex for thread-safe IMU data access
        std::mutex imu_mutex_;
        std::mutex mavlink_mutex_;

        std::mutex activate_mutex_;
        std::condition_variable activate_cv_;
        bool activation_complete_ = false;
        bool activation_successful_ = false;

        std::mutex deactivate_mutex_;
        std::condition_variable deactivate_cv_;
        bool deactivation_complete_ = false;
        bool deactivation_successful_ = false;

        std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
        std::unique_ptr<tf2_ros::TransformListener> tfListener_;

        bool initial_body_received_ = false;
        tf2::Transform initial_body_transform_;
        casadi::DM last_wrapped_roll;
        casadi::DM unwrap_roll_rt;

        casadi::DM last_wrapped_pitch;
        casadi::DM unwrap_pitch_rt;

        casadi::DM last_wrapped_yaw;
        casadi::DM unwrap_yaw_rt;
        bool first_imu_read = true;
        uvms::identification::HardwareSample identification_sample_;
        VehicleDisturbanceNoiseBinding noise_adaptation_;
        casadi::Function estimator_covariance_predict_;
        casadi::Function estimator_predict_;
        bool use_disturbance_ekf_ = false;
        // Cleared only by successful configuration with a new navigation prior.
        bool navigation_reinitialization_required_ = false;
        casadi::Function kinematic_update_, kinematic_gyro_correct_;
        casadi::Function estimator_correct_;
        std::vector<double> calibrated_estimator_parameters_;
        casadi::DM estimator_nominal_parameters_;
        std::array<double, 33> estimator_model_readback_{};
        casadi::DM estimator_applied_input_ = casadi::DM::zeros(6, 1);
        std::array<double, 6> estimated_disturbance_{};
        double estimator_valid_ = 0.0, estimator_step_ = 0.0;
        bool estimator_initialized_ = false;
        bool pressure_new_ = false, estimator_dvl_new_ = false;
        double imu_timeout_s_ = 0.5, pressure_timeout_s_ = 1.5, dvl_timeout_s_ = 0.5;
        std::chrono::steady_clock::time_point imu_received_{}, pressure_received_{}, dvl_received_{};
        std::array<double,3> dvl_valid_velocity_{};
        blue::dynamics::Covariance dvl_valid_covariance_{};
        std::array<std::chrono::steady_clock::time_point, 3> identification_received_{};
        std::atomic<uint64_t> imu_callback_count_{0}, imu_accepted_count_{0};
        std::atomic<uint64_t> imu_frame_rejections_{0}, imu_stamp_rejections_{0}, imu_orientation_rejections_{0};
        int64_t last_imu_stamp_ = -1;
        uint32_t last_pressure_stamp_ = 0;
        double last_dvl_stamp_ = -1.0;
        
        double control_energy_{0.0};
        double control_power_{0.0};
    };

} // namespace ros2_control_blue
#endif // ROS2_CONTROL_BLUE_REACH_5__BLUEROV_SYSTEM_MULTI_INTERFACE_HPP_
