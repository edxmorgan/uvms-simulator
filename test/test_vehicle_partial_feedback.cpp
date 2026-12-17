// Exercises estimator reads and command publication on isolated test topics.
#include <gtest/gtest.h>
#include "ros2_control_blue_reach_5/bluerov_system_multi_interface.hpp"
#include "ros2_control_blue_reach_5/sim_vehicle_system_multi_interface.hpp"
#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"
#include "ros2_control_blue_reach_5/kinematic_vehicle_filter.hpp"
#include <limits>
#include <optional>
#include <future>
#include <thread>
#include <random>

TEST(VehicleState, DefaultPoseIsStationaryWithIdentityOrientation) {
  blue::dynamics::Vehicle::Pose_vel state;
  for (double value : {state.position_x,state.position_y,state.position_z,
       state.roll,state.pitch,state.yaw,state.u,state.v,state.w,state.p,state.q,state.r,
       state.du,state.dv,state.dw,state.dp,state.dq,state.dr,
       state.orientation_x,state.orientation_y,state.orientation_z}) {
    EXPECT_DOUBLE_EQ(value,0.);
  }
  EXPECT_DOUBLE_EQ(state.orientation_w,1.);
}

namespace ros2_control_blue_reach_5 {
template<class Hardware>
void verify_wrench_variance_export(Hardware &hardware, hardware_interface::HardwareInfo &info,
                                  double *state_diagonal, std::array<double,36> &wrench_covariance) {
  info.gpios.resize(1);info.gpios[0].name="test_IOs";
  info.gpios[0].state_interfaces.resize(83);
  for(int i=0;i<83;++i) info.gpios[0].state_interfaces[i].name="field"+std::to_string(i);
  for(int i=0;i<6;++i) state_diagonal[12+i]=123.+i;
  wrench_covariance.fill(0.);
  auto interfaces=hardware.export_state_interfaces();
  int count=0;
  for(auto &interface:interfaces) {
    if(interface.get_interface_name().find("estimated_disturbance.variance.")!=0) continue;
    EXPECT_DOUBLE_EQ(interface.get_optional().value(),0.);
    wrench_covariance[7*count]=.01*(count+1);
    EXPECT_DOUBLE_EQ(interface.get_optional().value(),.01*(count+1));
    ++count;
  }
  EXPECT_EQ(count,6);
}
class SensorModelBarrier : public casadi::Callback {
public:
  SensorModelBarrier(const casadi::Function &model,
                     std::atomic<bool> &entered, std::atomic<bool> &released)
      : model_(model), entered_(entered), released_(released) {
    construct("sensor_model_barrier");
  }
  casadi_int get_n_in() override { return model_.n_in(); }
  casadi_int get_n_out() override { return model_.n_out(); }
  casadi::Sparsity get_sparsity_in(casadi_int i) override { return model_.sparsity_in(i); }
  casadi::Sparsity get_sparsity_out(casadi_int i) override { return model_.sparsity_out(i); }
  std::vector<casadi::DM> eval(const std::vector<casadi::DM> &args) const override {
    entered_.store(true);
    while (!released_.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return model_(args);
  }
private:
  casadi::Function model_;
  std::atomic<bool> &entered_, &released_;
};
class FailingSensorModel : public casadi::Callback {
public:
  FailingSensorModel(const casadi::Function &model, bool nonfinite)
      : model_(model), nonfinite_(nonfinite) { construct("failing_sensor_model"); }
  casadi_int get_n_in() override { return model_.n_in(); }
  casadi_int get_n_out() override { return model_.n_out(); }
  casadi::Sparsity get_sparsity_in(casadi_int i) override { return model_.sparsity_in(i); }
  casadi::Sparsity get_sparsity_out(casadi_int i) override { return model_.sparsity_out(i); }
  std::vector<casadi::DM> eval(const std::vector<casadi::DM> &args) const override {
    if (!nonfinite_) throw std::runtime_error("injected numerical model failure");
    auto output = model_(args);
    output[2](0) = std::numeric_limits<double>::quiet_NaN();
    return output;
  }
private:
  casadi::Function model_;
  bool nonfinite_;
};
struct HardwareEstimatorTestAccess {
  // Older numerical fixtures inject sensor snapshots directly. Prime the
  // accepted-observation slot without changing receipt age or consumption.
  static hardware_interface::return_type read_hardware(BlueRovSystemMultiInterfaceHardware &h,
      const rclcpp::Time &time,const rclcpp::Duration &period) {
    if(h.hw_vehicle_struct.dvl_state.velocity_valid) {
      h.dvl_valid_velocity_={h.hw_vehicle_struct.dvl_state.vx,h.hw_vehicle_struct.dvl_state.vy,h.hw_vehicle_struct.dvl_state.vz};
      h.dvl_valid_covariance_=h.hw_vehicle_struct.dvl_state.covariance;
    }
    return h.read(time,period);
  }

  static void variance_export_contract() {
    BlueRovSystemMultiInterfaceHardware h;
    verify_wrench_variance_export(h,h.info_,h.P_diag_,h.disturbance_covariance_);
  }
  static void legacy_elapsed_motion() {
    using casadi::DM;
    BlueRovSystemMultiInterfaceHardware h;
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("legacy_elapsed_motion_test");
    h.kinematic_update_=make_kinematic_vehicle_filter();
    const std::string dir=TEST_CASADI_DIR;
    h.utils_service.unwrap=casadi::external("unwrap",dir+"/libAngWrap.so");
    h.utils_service.pwm2rads=casadi::external("pwm_to_rads",dir+"/libPWM_RAD.so");
    h.hw_vehicle_struct.hw_thrust_structs_.resize(8);
    h.x_est_=DM::zeros(18,1);h.x_est_(6)=1.;
    h.P_est_=kinematic_vehicle_initial_covariance();
    h.Q_=kinematic_vehicle_process_covariance();h.R_=kinematic_vehicle_measurement_covariance();
    h.use_dvl_=true;h.hw_vehicle_struct.dvl_state.velocity_valid=true;
    h.hw_vehicle_struct.dvl_state.vx=1.;
    const auto fresh=[&] {
      h.imu_received_=h.pressure_received_=h.dvl_received_=std::chrono::steady_clock::now();
      h.imu_new_msg_=h.pressure_new_=h.estimator_dvl_new_=true;
    };
    fresh();
    constexpr double gap=.75;
    EXPECT_EQ(read_hardware(h,rclcpp::Time(1),rclcpp::Duration::from_seconds(gap)),hardware_interface::return_type::OK);
    EXPECT_NEAR(double(h.x_est_(0)),gap,1e-11);
    EXPECT_EQ(h.navigation_validity_[3],1.);
    // At this straight, constant-speed operating point the longitudinal
    // covariance is analytic. Discrete Q is added ONCE at the endpoint.
    const double px_prior=.001+gap*gap*.001+.25*std::pow(gap,4)*.001+.001;
    const double pv_prior=.001+gap*gap*.001+.001;
    const double pxv=gap*.001+.5*std::pow(gap,3)*.001;
    EXPECT_NEAR(double(h.P_est_(0,0)),px_prior-pxv*pxv/(pv_prior+.005),1e-11);
    EXPECT_NEAR(double(h.P_est_(6,6)),pv_prior*.005/(pv_prior+.005),1e-11);
    EXPECT_EQ(read_hardware(h,rclcpp::Time(2),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
    EXPECT_NEAR(double(h.x_est_(0)),gap+.005,1e-11);
    fresh();
    const DM held(std::vector<double>{0.,0.,0.,0.,1.,0.,0.});
    const auto after_gap=h.kinematic_update_(std::vector<DM>{
        h.x_est_,h.P_est_,1.25,held,h.Q_,h.R_,DM::ones(7,1)});
    EXPECT_EQ(read_hardware(h,rclcpp::Time(3),rclcpp::Duration::from_seconds(1.25)),hardware_interface::return_type::OK);
    EXPECT_FALSE(h.navigation_reinitialization_required_);
    EXPECT_EQ(h.navigation_validity_[3],1.);
    EXPECT_LT(double(DM::norm_inf(h.x_est_-after_gap[0])),1e-11);
    EXPECT_LT(double(DM::norm_inf(h.P_est_-after_gap[1])),1e-11);
    EXPECT_EQ(read_hardware(h,rclcpp::Time(4),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
    EXPECT_EQ(h.navigation_validity_[3],1.);
    // Publish only to this fixture's isolated actuator topic.
    h.utils_service.genForces2propThrust=casadi::external("F_thrusters",dir+"/libF_thrust.so");
    h.utils_service.from_thrust_to_pwm=casadi::external("getNpwm",dir+"/libThrust_PWM.so");
    h.utils_service.pwm_to_thrusts=casadi::external("pwm_to_thrusts",dir+"/libPWM_THRUST.so");
    h.hw_vehicle_struct.use_pwm=true;
    for(unsigned i=0;i<8;++i) {
      auto &thruster=h.hw_vehicle_struct.hw_thrust_structs_[i];
      thruster.channel=i+1;thruster.rc_direction=1;thruster.command_state_.command_pwm=1600.;
    }
    std::optional<mavros_msgs::msg::OverrideRCIn> received;
    auto subscription=h.node_topics_interface_->create_subscription<mavros_msgs::msg::OverrideRCIn>(
      "/test/legacy_gap_commands",10,[&](mavros_msgs::msg::OverrideRCIn::ConstSharedPtr message){received=*message;});
    h.override_rc_pub_=h.node_topics_interface_->create_publisher<mavros_msgs::msg::OverrideRCIn>("/test/legacy_gap_commands",10);
    h.rt_override_rc_pub_=std::make_unique<realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>>(h.override_rc_pub_);
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(std::chrono::steady_clock::now()<deadline && (!received || received->channels[0]!=1600)) {
      EXPECT_EQ(h.write(rclcpp::Time(5),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
      rclcpp::spin_some(h.node_topics_interface_);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_TRUE(received.has_value());EXPECT_EQ(received->channels[0],1600);
    EXPECT_EQ(h.on_deactivate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_FALSE(h.navigation_reinitialization_required_);
  }
  static void legacy_read() {
    using casadi::DM;
    BlueRovSystemMultiInterfaceHardware h;
    EXPECT_FALSE(h.use_disturbance_ekf_);
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("legacy_vehicle_read_test");
    h.kinematic_update_=make_kinematic_vehicle_filter();
    const std::string dir=TEST_CASADI_DIR;
    h.utils_service.unwrap=casadi::external("unwrap",dir+"/libAngWrap.so");
    h.utils_service.pwm2rads=casadi::external("pwm_to_rads",dir+"/libPWM_RAD.so");
    // Deliberately leave every experimental EKF function unloaded.
    EXPECT_TRUE(h.sensor_correct_.is_null());
    EXPECT_TRUE(h.sensor_model_.is_null());
    h.hw_vehicle_struct.hw_thrust_structs_.resize(8);
    h.x_est_=DM::zeros(18,1);h.x_est_(6)=.3;h.x_est_(12)=.4;h.x_est_(13)=.1;
    h.P_est_=kinematic_vehicle_initial_covariance();
    h.Q_=kinematic_vehicle_process_covariance();
    h.R_=kinematic_vehicle_measurement_covariance();
    h.use_dvl_=true;
    h.hw_vehicle_struct.depth_from_pressure2=.7;
    h.hw_vehicle_struct.imu_state.roll=.2;
    h.hw_vehicle_struct.imu_state.pitch=.1;
    h.hw_vehicle_struct.imu_state.yaw=.3;
    h.hw_vehicle_struct.dvl_state.velocity_valid=true;
    h.hw_vehicle_struct.dvl_state.vx=.4;
    h.hw_vehicle_struct.dvl_state.vy=.2;
    h.hw_vehicle_struct.dvl_state.vz=-.1;
    h.estimated_disturbance_.fill(123.);
    h.estimator_valid_=1.;
    const auto fresh=[&] {
      h.imu_received_=h.pressure_received_=h.dvl_received_=std::chrono::steady_clock::now();
      h.imu_new_msg_=h.pressure_new_=h.estimator_dvl_new_=true;
    };
    fresh();
    const DM raw(std::vector<double>{.7,.2,.1,.3,.4,.2,-.1});
    const auto original=casadi::external("ekf_update",dir+"/libEKF_next.so");
    const auto expected=original(std::vector<DM>{h.x_est_,h.P_est_,.01,raw,h.Q_,h.R_});
    EXPECT_EQ(read_hardware(h,rclcpp::Time(1),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_LT(double(DM::norm_inf(h.x_est_-expected[0])),1e-11);
    EXPECT_LT(double(DM::norm_inf(h.P_est_-expected[1])),1e-11);
    EXPECT_EQ(h.navigation_validity_,(std::array<double,4>{1.,1.,1.,1.}));
    EXPECT_DOUBLE_EQ(h.estimator_valid_,0.);
    for(double value:h.estimated_disturbance_)EXPECT_DOUBLE_EQ(value,0.);
    EXPECT_NEAR(h.hw_vehicle_struct.current_state_.du,double(expected[0](12)),1e-11);
    EXPECT_NEAR(h.hw_vehicle_struct.current_state_.dv,double(expected[0](13)),1e-11);
    EXPECT_GT(std::abs(h.hw_vehicle_struct.current_state_.du),.1);
    // April 2025 callback accepts every packet, even when bottom lock is
    // invalid, covariance is zero, or the sensor clock resets/duplicates.
    blue::dynamics::DVLVelocityMessage packet{};
    packet.velocity_valid=false;packet.time_of_validity=0;
    packet.vx=.12;packet.vy=-.03;packet.vz=.02;
    packet.covariance.data.fill(0.);
    const auto received=std::chrono::steady_clock::now()-std::chrono::seconds(5);
    for (long long stamp : {100LL,100LL,0LL,-1LL}) {
      packet.time_of_validity=stamp;
      h.receive_dvl_velocity(packet,received);
      EXPECT_EQ(h.hw_vehicle_struct.dvl_state.time_of_validity,stamp);
      EXPECT_EQ(h.dvl_valid_velocity_,(std::array<double,3>{.12,-.03,.02}));
      EXPECT_EQ(h.dvl_received_,received);
      EXPECT_FALSE(h.hw_vehicle_struct.dvl_state.velocity_valid);
      EXPECT_TRUE(h.new_dvl_data_available_);
    }
    const DM held(std::vector<double>{.7,.2,-.1,-.3,.12,-.03,.02});
    // No new messages for multiple reads: the original driver holds and
    // reuses the stored measurement, not prediction-only or a zero vector.
    for (int cycle=2;cycle<7;++cycle) {
      const auto expected_next=h.kinematic_update_(std::vector<DM>{
          h.x_est_,h.P_est_,.01,held,h.Q_,h.R_,DM::ones(7,1)});
      EXPECT_EQ(h.read(rclcpp::Time(cycle),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_LT(double(DM::norm_inf(h.x_est_-expected_next[0])),1e-11);
      EXPECT_LT(double(DM::norm_inf(h.P_est_-expected_next[1])),1e-11);
      EXPECT_EQ(h.navigation_validity_[2],0.); // Honest diagnostic, no veto.
      EXPECT_EQ(h.navigation_validity_[3],1.);
      EXPECT_FALSE(h.navigation_reinitialization_required_);
    }
    packet.velocity_valid=true;packet.vx=.2;
    h.receive_dvl_velocity(packet);
    EXPECT_EQ(h.read(rclcpp::Time(7),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_EQ(h.navigation_validity_[2],1.);
    EXPECT_EQ(h.navigation_validity_[3],1.);
  }
  static void command_forwarding_without_dvl() {
    using casadi::DM;
    BlueRovSystemMultiInterfaceHardware h;
    h.node_topics_interface_ = std::make_shared<rclcpp::Node>("vehicle_command_regression");
    const std::string dir = TEST_CASADI_DIR;
    h.utils_service.genForces2propThrust = casadi::external("F_thrusters", dir+"/libF_thrust.so");
    h.utils_service.from_thrust_to_pwm = casadi::external("getNpwm", dir+"/libThrust_PWM.so");
    h.utils_service.pwm_to_thrusts = casadi::external("pwm_to_thrusts", dir+"/libPWM_THRUST.so");
    h.hw_vehicle_struct.hw_thrust_structs_.resize(8);
    for (unsigned i=0; i<8; ++i) {
      auto &thruster = h.hw_vehicle_struct.hw_thrust_structs_[i];
      thruster.channel = i+1;
      thruster.rc_direction = i%2 ? -1 : 1;
      thruster.command_state_.command_pwm = 1800.;
    }
    h.hw_vehicle_struct.use_pwm = true;
    h.manual_control_ = false;
    h.use_dvl_ = false;
    h.estimator_valid_ = 0.;
    h.navigation_sensors_valid_ = false;
    std::optional<mavros_msgs::msg::OverrideRCIn> received;
    auto subscription = h.node_topics_interface_->create_subscription<mavros_msgs::msg::OverrideRCIn>(
      "/test/vehicle_command_forwarding", 10,
      [&](mavros_msgs::msg::OverrideRCIn::ConstSharedPtr message) { received = *message; });
    h.override_rc_pub_ = h.node_topics_interface_->create_publisher<mavros_msgs::msg::OverrideRCIn>(
      "/test/vehicle_command_forwarding", 10);
    h.rt_override_rc_pub_ = std::make_unique<realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>>(h.override_rc_pub_);
    h.rt_override_rc_pub_->lock();
    h.rt_override_rc_pub_->msg_.channels.fill(mavros_msgs::msg::OverrideRCIn::CHAN_NOCHANGE);
    h.rt_override_rc_pub_->unlock();
    const auto await_command = [&](const auto &matches) {
      const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(2);
      while (std::chrono::steady_clock::now()<deadline) {
        EXPECT_EQ(h.write(rclcpp::Time(1),rclcpp::Duration::from_seconds(.005)),
                  hardware_interface::return_type::OK);
        rclcpp::spin_some(h.node_topics_interface_);
        if (received && matches(*received)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      return false;
    };
    ASSERT_TRUE(await_command([](const auto &message) { return message.channels[0]==1800; }));
    for (unsigned i=0; i<8; ++i) EXPECT_EQ(received->channels[i],i%2 ? 1200 : 1800);
    // A connected dry DVL does not alter the explicitly requested PWM path.
    h.use_dvl_ = true;
    h.hw_vehicle_struct.dvl_state.velocity_valid = false;
    h.hw_vehicle_struct.hw_thrust_structs_[0].command_state_.command_pwm = std::numeric_limits<double>::quiet_NaN();
    h.hw_vehicle_struct.hw_thrust_structs_[1].command_state_.command_pwm = 2200.;
    ASSERT_TRUE(await_command([](const auto &message) { return message.channels[0]==1500 && message.channels[1]==1100; }));
    // Exercise the normal force-allocation path with the same invalid observer.
    h.hw_vehicle_struct.use_pwm = false;
    h.hw_vehicle_struct.command_state_.Fx = 2.;
    ASSERT_TRUE(await_command([](const auto &message) {
      return message.channels[0]!=1500 && message.channels[0]!=1800;
    }));
    for (unsigned i=0; i<8; ++i) EXPECT_TRUE(received->channels[i]>=1100 && received->channels[i]<=1900);
  }
  static void adaptation_configuration() {
    BlueRovSystemMultiInterfaceHardware h;
    const std::vector<double> full{.001,0.,0.,0.,0.,0., 0.,.001,0.,0.,0.,0.,
      0.,0.,.001,0.,0.,0., 0.,0.,0.,.001,0.,0., 0.,0.,0.,0.,.001,0., 0.,0.,0.,0.,0.,.001};
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("adaptation_full_covariance_test",
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("ekf_adapt_wrench_process_noise",true),
        rclcpp::Parameter("ekf_wrench_process_covariance",full)}));
    EXPECT_THROW(h.configure_sensor_measurements(),std::invalid_argument);
  }
  static void covariance_and_pressure() {
    using casadi::DM;
    BlueRovSystemMultiInterfaceHardware h;
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("hardware_sensor_config_test",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("surface_pressure_pa",100000.)}));
    h.configure_sensor_measurements();
    sensor_msgs::msg::Imu imu;imu.header.frame_id="base_link";
    imu.header.stamp=rclcpp::Time(1,0,RCL_ROS_TIME);
    imu.angular_velocity.x=.1;imu.angular_velocity.y=.2;imu.angular_velocity.z=.3;
    imu.linear_acceleration.z=9.80665;
    h.receive_raw_imu(imu);
    EXPECT_DOUBLE_EQ(h.raw_imu_measurement_[1],-.2);
    EXPECT_DOUBLE_EQ(h.raw_imu_measurement_[5],-9.80665);
    EXPECT_DOUBLE_EQ(h.raw_imu_new_[0],1.);
    EXPECT_TRUE(h.raw_imu_available_[0]); EXPECT_TRUE(h.raw_imu_available_[1]);
    h.raw_imu_new_.fill(0.);h.receive_raw_imu(imu);
    EXPECT_DOUBLE_EQ(h.raw_imu_new_[0],0.); // identical timestamp is never new
    imu.header.stamp=rclcpp::Time(2,0,RCL_ROS_TIME);
    imu.linear_acceleration_covariance[0]=-1.;h.receive_raw_imu(imu);
    EXPECT_DOUBLE_EQ(h.raw_imu_new_[0],1.);EXPECT_DOUBLE_EQ(h.raw_imu_new_[3],0.);
    EXPECT_TRUE(h.raw_imu_available_[0]); EXPECT_FALSE(h.raw_imu_available_[1]);
    EXPECT_DOUBLE_EQ(h.pressureToDepth(1000.,997.),0.);
    EXPECT_NEAR(h.pressureToDepth((100000.+997.*9.80665*2.)/100.,997.),2.,1e-12);
    EXPECT_THROW(h.pressureToDepth(1000.,0.),std::invalid_argument);
    h.R_=DM::eye(7);
    const std::array<double,9> covariance{.0001,.00002,-.00001,.00002,.0002,.00003,-.00001,.00003,.0003};
    h.dvl_valid_covariance_.data=covariance;
    ASSERT_TRUE(h.update_dvl_measurement_covariance());
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)
      EXPECT_DOUBLE_EQ(double(h.R_(4+i,4+j)),covariance[3*i+j]);
    const auto ros_covariance=h.dvl_ros_covariance(h.dvl_valid_covariance_);
    constexpr double signs[3]={1.,-1.,-1.};
    for(int i=0;i<6;++i)for(int j=0;j<6;++j)
      EXPECT_DOUBLE_EQ(ros_covariance[6*i+j],i<3 && j<3 ? signs[i]*signs[j]*covariance[3*i+j] : 0.);
    h.sensor_mounts_.dvl_to_body = Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Eigen::Matrix3d sensor_covariance;
    for(int i=0;i<3;++i)for(int j=0;j<3;++j) sensor_covariance(i,j)=covariance[3*i+j];
    const Eigen::Matrix3d body_covariance=h.sensor_mounts_.dvl_to_body*sensor_covariance*h.sensor_mounts_.dvl_to_body.transpose();
    ASSERT_TRUE(h.update_dvl_measurement_covariance());
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)
      EXPECT_NEAR(double(h.R_(4+i,4+j)),body_covariance(i,j),1e-15);
    const auto good=h.R_;
    for (auto bad:std::vector<std::array<double,9>>{
        {},{-1.,0.,0.,0.,1.,0.,0.,0.,1.},
        {1.,2.,0.,2.,1.,0.,0.,0.,1.},
        {1.,.1,0.,0.,1.,0.,0.,0.,1.},
        {std::numeric_limits<double>::quiet_NaN(),0.,0.,0.,1.,0.,0.,0.,1.}}) {
      h.dvl_valid_covariance_.data=bad;
      EXPECT_FALSE(h.update_dvl_measurement_covariance());
      EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.R_-good)),0.);
    }
  }
  static void run() {
    using casadi::DM;
    BlueRovSystemMultiInterfaceHardware h;
    h.use_disturbance_ekf_=true;
    h.node_topics_interface_ = std::make_shared<rclcpp::Node>("partial_feedback_test");
    const std::string dir = TEST_CASADI_DIR;
    h.estimator_predict_ = casadi::external("disturbance_ekf_predict",dir+"/libdisturbanceEKF_next.so");
    h.estimator_covariance_predict_=casadi::external("disturbance_ekf_predict_covariance",dir+"/libdisturbanceEKF_next.so");
    h.estimator_correct_ = casadi::external("disturbance_ekf_correct",dir+"/libdisturbanceEKF_next.so");
    h.sensor_correct_ = casadi::external("disturbance_ekf_sensor_correct",dir+"/libdisturbanceEKF_next.so");
    h.sensor_model_=casadi::external("vehicle_sensor_model",dir+"/libdisturbanceEKF_next.so");
    h.utils_service.uv_Exkalman_update = casadi::external("disturbance_ekf_update",dir+"/libdisturbanceEKF_next.so");
    h.utils_service.unwrap = casadi::external("unwrap",dir+"/libAngWrap.so");
    h.utils_service.pwm2rads = casadi::external("pwm_to_rads",dir+"/libPWM_RAD.so");
    h.estimator_nominal_parameters_ = DM(default_nominal_vehicle_parameters());
    h.x_est_=DM::zeros(18,1); h.P_est_=DM::eye(18)*.001;
    h.Q_=DM::eye(18)*.001; h.R_=DM::eye(7)*.01;
    h.hw_vehicle_struct.dvl_state.covariance.data={.0001,.00002,0.,.00002,.0002,0.,0.,0.,.0003};
    // Production appends eight configured thrusters after reserving capacity.
    // This fixture bypasses on_init, so construct the elements explicitly.
    h.hw_vehicle_struct.hw_thrust_structs_.resize(8);
    for(auto &t:h.hw_vehicle_struct.hw_thrust_structs_)t.command_state_.command_pwm=1500;
    auto sensors=[&](){
      h.imu_received_=h.pressure_received_=std::chrono::steady_clock::now();
      h.raw_imu_received_=h.imu_received_;
      h.raw_imu_available_[0]=true;
      h.imu_new_msg_=h.pressure_new_=true;
      h.hw_vehicle_struct.depth_from_pressure2=.1;
      h.hw_vehicle_struct.imu_state.roll=.2;
      h.hw_vehicle_struct.imu_state.pitch=.1;
      h.hw_vehicle_struct.imu_state.yaw=.3;
    };
    sensors();
    h.hw_vehicle_struct.dvl_state.vx=std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(read_hardware(h,rclcpp::Time(1),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_TRUE(h.estimator_initialized_);
    EXPECT_TRUE(h.navigation_sensors_valid_);
    EXPECT_EQ(h.estimator_valid_,0.0);
    EXPECT_EQ(h.navigation_validity_, (std::array<double,4>{1.,1.,0.,1.}));
    EXPECT_EQ(h.identification_sample_.valid,0.0);
    EXPECT_NEAR(h.hw_vehicle_struct.estimate_state_.position_z,.1,1e-8);
    EXPECT_NEAR(h.hw_vehicle_struct.estimate_state_.roll,.2,1e-8);
    EXPECT_NEAR(h.hw_vehicle_struct.estimate_state_.pitch,-.1,1e-8);
    // Acquisition of a valid synchronized DVL observation restores the observer.
    sensors();h.use_dvl_=true;h.estimator_dvl_new_=true;
    h.dvl_received_=h.imu_received_;
    h.hw_vehicle_struct.dvl_state.velocity_valid=true;
    h.hw_vehicle_struct.dvl_state.vx=0.;h.hw_vehicle_struct.dvl_state.vy=0.;h.hw_vehicle_struct.dvl_state.vz=0.;
    EXPECT_EQ(read_hardware(h,rclcpp::Time(2),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_EQ(h.estimator_valid_,1.0);
    EXPECT_EQ(h.navigation_validity_, (std::array<double,4>{1.,1.,1.,1.}));
    const auto disturbance=h.x_est_(casadi::Slice(12,18));
    // Bottom-lock loss must not stop pose updates or fabricate a velocity update.
    sensors();h.estimator_dvl_new_=false;h.hw_vehicle_struct.dvl_state.velocity_valid=false;
    h.hw_vehicle_struct.dvl_state.vx=std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(read_hardware(h,rclcpp::Time(3),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_EQ(h.estimator_valid_,0.0);
    EXPECT_TRUE(h.navigation_sensors_valid_);
    EXPECT_EQ(h.identification_sample_.valid,0.0);
    EXPECT_NEAR(double(DM::norm_inf(h.x_est_(casadi::Slice(12,18))-disturbance)),0.,1e-12);
    // DVL recovery is sensor-driven in BOTH manual and non-manual launches.
    for (const bool manual : {false, true}) {
      h.manual_control_=manual;
      sensors(); h.estimator_dvl_new_=true;
      h.dvl_received_=h.imu_received_;
      h.hw_vehicle_struct.dvl_state.velocity_valid=true;
      h.hw_vehicle_struct.dvl_state.vx=.25;
      const double predicted_vx=double(h.estimator_predict_(std::vector<DM>{
          h.x_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.01})[0](6));
      EXPECT_EQ(read_hardware(h,rclcpp::Time(4),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.estimator_valid_,1.0);
      EXPECT_GT(std::abs(double(h.x_est_(6))-predicted_vx),1e-6);
      EXPECT_FALSE(h.estimator_dvl_new_);
      // A stale packet is unavailable even when its validity flag is true.
      sensors(); h.dvl_received_=std::chrono::steady_clock::now()-std::chrono::seconds(1);
      EXPECT_EQ(read_hardware(h,rclcpp::Time(5),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.estimator_valid_,0.0);
      EXPECT_TRUE(h.navigation_sensors_valid_);
    }
    // 70 Hz read loop, 10 Hz IMU/DVL and 2 Hz pressure, with different
    // arrival phases. Receipt ages are injected; no wall-clock sleeps needed.
    for (int step=0; step<350; ++step) {
      const auto now=std::chrono::steady_clock::now();
      h.imu_received_=now-std::chrono::milliseconds((step%7)*14);
      h.pressure_received_=now-std::chrono::milliseconds((step%35)*14+30);
      h.dvl_received_=now-std::chrono::milliseconds(((step+3)%7)*14);
      h.imu_new_msg_=step%7==0;
      h.pressure_new_=step%35==0;
      h.estimator_dvl_new_=(step+3)%7==0;
      h.hw_vehicle_struct.dvl_state.velocity_valid=true;
      EXPECT_EQ(read_hardware(h,rclcpp::Time(6),rclcpp::Duration::from_seconds(1./70.)),hardware_interface::return_type::OK);
      EXPECT_TRUE(h.navigation_sensors_valid_);
      EXPECT_EQ(h.estimator_valid_,1.0);
      EXPECT_FALSE(h.imu_new_msg_ || h.pressure_new_ || h.estimator_dvl_new_);
    }
    // Jitter beyond one pressure period does not reset or stop the filter.
    h.pressure_received_=std::chrono::steady_clock::now()-std::chrono::milliseconds(600);
    const auto prediction=h.estimator_predict_(std::vector<DM>{
        h.x_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.01});
    const auto continuous_prediction=casadi_reach_alpha_5::predict_disturbance_covariance(
        h.estimator_covariance_predict_,h.x_est_,h.P_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.01,h.Q_);
    const DM predicted_cov=continuous_prediction[1];
    EXPECT_EQ(read_hardware(h,rclcpp::Time(7),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_TRUE(h.navigation_sensors_valid_);
    EXPECT_EQ(h.estimator_valid_,1.0);
    // No new packets: prediction only, never re-fuse stored measurements.
    EXPECT_NEAR(double(DM::norm_inf(h.x_est_-prediction[0])),0.,1e-10);
    EXPECT_NEAR(double(DM::norm_inf(h.P_est_-predicted_cov)),0.,1e-10);
    h.pressure_received_=std::chrono::steady_clock::now()-std::chrono::seconds(2);
    const double previous_step=h.estimator_step_;
    EXPECT_EQ(read_hardware(h,rclcpp::Time(8),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_FALSE(h.navigation_sensors_valid_);
    EXPECT_EQ(h.navigation_validity_[1],0.);
    EXPECT_EQ(h.estimator_valid_,0.0);
    EXPECT_TRUE(h.estimator_initialized_);
    EXPECT_GT(h.estimator_step_,previous_step);
    sensors();
    h.dvl_received_=h.imu_received_; h.estimator_dvl_new_=true;
    read_hardware(h,rclcpp::Time(9),rclcpp::Duration::from_seconds(.01));
    EXPECT_TRUE(h.navigation_sensors_valid_);
    EXPECT_EQ(h.estimator_valid_,1.0);
    // A new sensor callback must complete while estimation is still running.
    std::atomic<bool> entered{false}, released{false};
    const auto original_model = h.sensor_model_;
    SensorModelBarrier barrier(original_model, entered, released);
    h.sensor_model_ = barrier;
    auto reader = std::async(std::launch::async, [&] {
      return read_hardware(h,rclcpp::Time(4),rclcpp::Duration::from_seconds(.01));
    });
    const auto deadline = std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while (!entered.load() && std::chrono::steady_clock::now()<deadline)
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    EXPECT_TRUE(entered.load());
    auto receiver = std::async(std::launch::async, [&] {
      sensor_msgs::msg::Imu message;
      message.header.frame_id = "base_link";
      message.header.stamp = rclcpp::Time(10,0,RCL_ROS_TIME);
      message.angular_velocity.x = .2;
      h.receive_raw_imu(message);
    });
    EXPECT_EQ(receiver.wait_for(std::chrono::milliseconds(50)),std::future_status::ready);
    released.store(true);
    receiver.get();
    EXPECT_EQ(reader.get(),hardware_interface::return_type::OK);
    EXPECT_EQ(h.raw_imu_new_[0],1.);
    h.sensor_model_ = original_model;
    // Missing essential sensors invalidates the estimator observation set.
    h.imu_received_={};
    read_hardware(h,rclcpp::Time(4),rclcpp::Duration::from_seconds(.01));
    EXPECT_FALSE(h.navigation_sensors_valid_);
    EXPECT_EQ(h.navigation_validity_[0],0.);
    // Observer failures retain the last published finite navigation state and
    // do not tear down otherwise healthy sensor/command transport.
    h.utils_service.genForces2propThrust = casadi::external("F_thrusters", dir+"/libF_thrust.so");
    h.utils_service.from_thrust_to_pwm = casadi::external("getNpwm", dir+"/libThrust_PWM.so");
    h.utils_service.pwm_to_thrusts = casadi::external("pwm_to_thrusts", dir+"/libPWM_THRUST.so");
    h.hw_vehicle_struct.use_pwm = true;
    for (unsigned i=0;i<8;++i) {
      h.hw_vehicle_struct.hw_thrust_structs_[i].channel=i+1;
      h.hw_vehicle_struct.hw_thrust_structs_[i].rc_direction=1;
      h.hw_vehicle_struct.hw_thrust_structs_[i].command_state_.command_pwm=1600.;
    }
    std::optional<mavros_msgs::msg::OverrideRCIn> received;
    auto subscription=h.node_topics_interface_->create_subscription<mavros_msgs::msg::OverrideRCIn>(
      "/test/vehicle_observer_failure_commands",10,
      [&](mavros_msgs::msg::OverrideRCIn::ConstSharedPtr message){received=*message;});
    h.override_rc_pub_=h.node_topics_interface_->create_publisher<mavros_msgs::msg::OverrideRCIn>(
      "/test/vehicle_observer_failure_commands",10);
    h.rt_override_rc_pub_=std::make_unique<realtime_tools::RealtimePublisher<mavros_msgs::msg::OverrideRCIn>>(h.override_rc_pub_);
    const auto command_still_delivered=[&] {
      received.reset();
      const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
      while(std::chrono::steady_clock::now()<deadline) {
        EXPECT_EQ(h.write(rclcpp::Time(10),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
        rclcpp::spin_some(h.node_topics_interface_);
        if(received && received->channels[0]==1600) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      return false;
    };
    for (const bool nonfinite:{false,true}) {
      sensors();h.dvl_received_=h.imu_received_;
      const auto last_finite=h.x_est_;
      const auto last_covariance=h.P_est_;
      const auto last_pose=h.hw_vehicle_struct.current_state_.position_z;
      FailingSensorModel failed(original_model,nonfinite);
      h.sensor_model_=failed;
      EXPECT_EQ(read_hardware(h,rclcpp::Time(10),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.navigation_validity_[3],0.);
      EXPECT_EQ(h.estimator_valid_,0.);
      EXPECT_FALSE(h.estimator_initialized_);
      EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.x_est_-last_finite)),0.);
      EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.P_est_-last_covariance)),0.);
      EXPECT_DOUBLE_EQ(h.hw_vehicle_struct.current_state_.position_z,last_pose);
      EXPECT_TRUE(command_still_delivered());
      h.sensor_model_=original_model;
      sensors();h.dvl_received_=h.imu_received_;
      // Healthy packets alone cannot account for the failed update's elapsed
      // motion. Only the explicit configuration initializer supplies a new prior.
      EXPECT_EQ(read_hardware(h,rclcpp::Time(11),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.navigation_validity_[3],0.);
      EXPECT_TRUE(h.navigation_reinitialization_required_);
      h.reset_navigation_prior();
      sensors();h.dvl_received_=h.imu_received_;
      EXPECT_EQ(read_hardware(h,rclcpp::Time(11),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.navigation_validity_[3],1.);
    }
    for(const double bad_period:{0.,-.01,.75}) {
      h.reset_navigation_prior();
      sensors();h.dvl_received_=h.imu_received_;
      EXPECT_EQ(read_hardware(h,rclcpp::Time(12),rclcpp::Duration::from_seconds(bad_period)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.navigation_validity_[3],0.);
      EXPECT_FALSE(h.estimator_initialized_);
      EXPECT_TRUE(h.navigation_reinitialization_required_);
      EXPECT_TRUE(command_still_delivered());
      sensors();h.dvl_received_=h.imu_received_;
      EXPECT_EQ(read_hardware(h,rclcpp::Time(12),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.navigation_validity_[3],0.);
      EXPECT_TRUE(h.navigation_reinitialization_required_);
    }
    h.reset_navigation_prior();
    sensors();h.dvl_received_=h.imu_received_;
    EXPECT_EQ(read_hardware(h,rclcpp::Time(13),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
    EXPECT_EQ(h.navigation_validity_[3],1.);
    // Fresh AHRS attitude must not conceal absent/stale angular-rate samples.
    for (const bool missing : {true, false}) {
      sensors();h.dvl_received_=h.imu_received_;
      h.raw_imu_received_=missing ? std::chrono::steady_clock::time_point{} :
          std::chrono::steady_clock::now()-std::chrono::seconds(1);
      EXPECT_EQ(read_hardware(h,rclcpp::Time(14),rclcpp::Duration::from_seconds(.01)),hardware_interface::return_type::OK);
      EXPECT_EQ(h.navigation_validity_[0],0.);
      EXPECT_EQ(h.navigation_validity_[3],1.);
      EXPECT_TRUE(command_still_delivered());
    }
  }
};
}
TEST(VehiclePartialFeedback, NoDvlAcquisitionAndLoss) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::run();
  rclcpp::shutdown();
}

namespace ros2_control_blue_reach_5 {
struct SimEstimatorTestAccess {
  static void variance_export_contract() {
    SimVehicleSystemMultiInterfaceHardware h;
    verify_wrench_variance_export(h,h.info_,h.P_diag_,h.disturbance_covariance_);
  }
  static void legacy_default_feedback() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h, experimental_sensor_source;
    EXPECT_FALSE(h.use_disturbance_ekf_);
    experimental_sensor_source.use_disturbance_ekf_=true;
    const auto options=rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("sim_sensor_noise_seed",int64_t(931)),
        rclcpp::Parameter("sim_sensor_rates_hz",std::vector<double>{10.,200.,10.})});
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("sim_legacy_feedback",options);
    experimental_sensor_source.node_topics_interface_=std::make_shared<rclcpp::Node>("sim_experimental_sensor_source",options);
    h.configure_estimator_noise();experimental_sensor_source.configure_estimator_noise();
    h.kinematic_update_=make_kinematic_vehicle_filter();
    EXPECT_TRUE(h.estimator_covariance_predict_.is_null());
    EXPECT_TRUE(h.sensor_correct_.is_null());
    EXPECT_TRUE(h.physical_sensor_model_.is_null()); // This read-only fixture does not step the plant.
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.Q_-kinematic_vehicle_process_covariance())),0.);
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.R_-kinematic_vehicle_measurement_covariance())),0.);
    h.hw_vehicle_struct.default_state_.position_z=2.;
    h.hw_vehicle_struct.default_state_.u=.3;
    h.hw_vehicle_struct.default_state_.Fx=99.;
    h.reset_vehicle_simulation_state();
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.P_est_-kinematic_vehicle_initial_covariance())),0.);
    EXPECT_DOUBLE_EQ(double(h.x_est_(12)),0.);
    std::vector<double> truth(12,0.);truth[2]=2.;truth[6]=.3;
    std::array<double,7> first_sample{};
    for(int step=0;step<50;++step) {
      truth[6]+=.001;
      const auto measurement=h.sample_vehicle_measurements(truth,.005);
      EXPECT_EQ(measurement,experimental_sensor_source.sample_vehicle_measurements(truth,.005));
      if(step==0) first_sample=measurement;
      h.hw_vehicle_struct.depth_from_pressure2=measurement[0];
      h.hw_vehicle_struct.imu_state.roll_unwrap=measurement[1];
      h.hw_vehicle_struct.imu_state.pitch_unwrap=-measurement[2];
      h.hw_vehicle_struct.imu_state.yaw_unwrap=-measurement[3];
      h.hw_vehicle_struct.dvl_state.vx=measurement[4];
      h.hw_vehicle_struct.dvl_state.vy=measurement[5];
      h.hw_vehicle_struct.dvl_state.vz=measurement[6];
      const auto expected=h.kinematic_update_(std::vector<DM>{h.x_est_,h.P_est_,.005,
          DM(std::vector<double>(measurement.begin(),measurement.end())),h.Q_,h.R_,
          DM(std::vector<double>(h.sensor_new_.begin(),h.sensor_new_.end()))});
      h.estimator_completed_dt_=.005;h.sim_step_+=1.;
      EXPECT_EQ(h.read(rclcpp::Time(step+1),rclcpp::Duration::from_seconds(.1)),hardware_interface::return_type::OK);
      EXPECT_LT(double(DM::norm_inf(h.x_est_-expected[0])),1e-11);
      EXPECT_LT(double(DM::norm_inf(h.P_est_-expected[1])),1e-11);
      EXPECT_DOUBLE_EQ(h.estimator_step_,h.sim_step_);
      EXPECT_DOUBLE_EQ(h.estimator_valid_,0.);
      for(double value:h.estimated_disturbance_)EXPECT_DOUBLE_EQ(value,0.);
      EXPECT_DOUBLE_EQ(h.hw_vehicle_struct.estimate_state_.du,double(h.x_est_(12)));
      const DM consumed=h.x_est_;
      EXPECT_EQ(h.read(rclcpp::Time(step+1),rclcpp::Duration::from_seconds(.1)),hardware_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.x_est_-consumed)),0.);
    }
    EXPECT_GT(std::abs(double(h.x_est_(12))),1e-9);
    h.reset_vehicle_simulation_state();
    truth.assign(12,0.);truth[2]=2.;truth[6]=.301;
    EXPECT_EQ(h.sample_vehicle_measurements(truth,.005),first_sample);
    EXPECT_DOUBLE_EQ(double(h.x_est_(6)),.3);
    EXPECT_DOUBLE_EQ(double(h.x_est_(12)),0.);
    EXPECT_DOUBLE_EQ(h.estimator_step_,0.);
    EXPECT_DOUBLE_EQ(h.estimator_valid_,0.);
  }
  static void sensor_reset_and_rotated_dvl() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h;
    h.use_disturbance_ekf_=true;
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("sensor_mount_reset_test");
    h.configure_estimator_noise();
    h.sensor_mounts_.offsets = {0,0,0,-.06,0,.105,-.15,0,-.12};
    h.sensor_offsets_=DM(std::vector<double>(h.sensor_mounts_.offsets.begin(),h.sensor_mounts_.offsets.end()));
    h.sensor_mounts_.dvl_to_body = Eigen::AngleAxisd(.7,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    blue::dynamics::Vehicle::Pose_vel state{};
    state.position_z=2.;state.setEuler(.2,.4,-.3);
    state.u=.2;state.v=-.1;state.w=.05;state.p=.1;state.q=-.2;state.r=.3;
    h.hw_vehicle_struct.default_state_=state;
    h.reset_vehicle_simulation_state();
    const Eigen::Vector3d body_velocity=Eigen::Vector3d(state.u,state.v,state.w)+
        Eigen::Vector3d(state.p,state.q,state.r).cross(Eigen::Vector3d(-.06,0,.105));
    const Eigen::Vector3d sensor_velocity=h.sensor_mounts_.dvl_to_body.transpose()*body_velocity;
    EXPECT_NEAR(h.hw_vehicle_struct.depth_from_pressure2,
        2.+.15*std::sin(.4)-.12*std::cos(.4)*std::cos(.2),1e-12);
    EXPECT_NEAR(h.hw_vehicle_struct.dvl_state.vx,sensor_velocity[0],1e-12);
    EXPECT_NEAR(h.hw_vehicle_struct.dvl_state.vy,sensor_velocity[1],1e-12);
    EXPECT_NEAR(h.hw_vehicle_struct.dvl_state.vz,sensor_velocity[2],1e-12);
    EXPECT_TRUE(std::isnan(h.hw_vehicle_struct.imu_state.linear_acceleration_x));
    EXPECT_TRUE(std::isnan(h.hw_vehicle_struct.imu_state.linear_acceleration_y));
    EXPECT_TRUE(std::isnan(h.hw_vehicle_struct.imu_state.linear_acceleration_z));
    EXPECT_TRUE(std::all_of(h.raw_imu_new_.begin(),h.raw_imu_new_.end(),[](double v){return v==0.;}));

    // Exercise the estimator's actual read boundary with rotated sensor axes.
    const std::string library=std::string(TEST_CASADI_DIR)+"/libdisturbanceEKF_next.so";
    h.estimator_covariance_predict_=casadi::external("disturbance_ekf_predict_covariance",library);
    h.sensor_correct_=casadi::external("disturbance_ekf_sensor_correct",library);
    h.physical_sensor_model_=casadi::external("vehicle_sensor_model",library);
    h.sim_step_=1.;h.estimator_completed_dt_=.005;h.sensor_new_.fill(1.);
    DM y=DM::zeros(13,1);y(0)=h.hw_vehicle_struct.depth_from_pressure2;
    y(1)=state.roll;y(2)=state.pitch;y(3)=state.yaw;
    for(int i=0;i<3;++i)y(4+i)=body_velocity[i];
    DM mask=DM::zeros(13,1);for(int i=0;i<7;++i)mask(i)=1.;
    const auto prior=casadi_reach_alpha_5::predict_disturbance_covariance(
        h.estimator_covariance_predict_,h.x_est_,h.P_est_,h.estimator_applied_input_,
        h.estimator_nominal_parameters_,.005,h.Q_);
    const auto expected=h.sensor_correct_(std::vector<DM>{prior[0],prior[1],h.estimator_applied_input_,
        h.estimator_nominal_parameters_,y,h.sensor_R_,mask,1.,h.sensor_offsets_,h.sensor_gravity_});
    ASSERT_EQ(h.read(rclcpp::Time(1),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
    EXPECT_NEAR(double(DM::norm_inf(h.x_est_-expected[0])),0.,1e-12);
    EXPECT_NEAR(double(DM::norm_inf(h.P_est_-expected[1])),0.,1e-12);
  }

  static void displaced_sensor_sampling() {
    SimVehicleSystemMultiInterfaceHardware h;
    h.use_disturbance_ekf_=true;
    h.sensor_mounts_.offsets = {0,0,0,-.06,0,.105,-.15,0,-.12};
    h.sensor_rates_ = {0.,0.,0.};
    h.sensor_noise_requested_.store(false);
    std::vector<double> state(12,0.);state[2]=2.;state[4]=.4;state[11]=.3;
    const auto y=h.sample_vehicle_measurements(state,.005);
    EXPECT_NEAR(y[0],2.+.15*std::sin(.4)-.12*std::cos(.4),1e-12);
    EXPECT_NEAR(y[4],0.,1e-12); EXPECT_NEAR(y[5],-.018,1e-12);
  }

  static void independent_measurement_noise() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware baseline, assumed;
    baseline.use_disturbance_ekf_=assumed.use_disturbance_ekf_=true;
    baseline.node_topics_interface_=std::make_shared<rclcpp::Node>("noise_baseline");
    assumed.node_topics_interface_=std::make_shared<rclcpp::Node>("noise_assumed",
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("depth_attitude_measurement_variances",std::vector<double>{.01,.02,.03,.04}),
        rclcpp::Parameter("dvl_measurement_covariance",std::vector<double>{.1,.01,0.,.01,.2,0.,0.,0.,.3}),
        rclcpp::Parameter("raw_imu_measurement_variances",std::vector<double>{.1,.2,.3,.4,.5,.6})}));
    baseline.configure_estimator_noise();assumed.configure_estimator_noise();
    EXPECT_DOUBLE_EQ(baseline.sensor_noise_enabled_,1.);
    EXPECT_DOUBLE_EQ(baseline.apply_sensor_noise(.123),.123);
    baseline.sensor_noise_requested_.store(false);
    assumed.sensor_noise_requested_.store(false);
    EXPECT_EQ(baseline.sample_vehicle_measurements(std::vector<double>(12,0.)),
              (std::array<double,7>{}));
    assumed.sample_vehicle_measurements(std::vector<double>(12,0.));
    baseline.sensor_noise_requested_.store(true);
    assumed.sensor_noise_requested_.store(true);
    for(int i=0;i<4;++i) EXPECT_DOUBLE_EQ(double(assumed.R_(i,i)),.01*(i+1));
    EXPECT_DOUBLE_EQ(double(assumed.R_(4,5)),.01);
    EXPECT_DOUBLE_EQ(double(assumed.sensor_R_(12,12)),.6);
    EXPECT_EQ(baseline.raw_imu_std_,assumed.raw_imu_std_);
    for(int i=0;i<100;++i)
      EXPECT_EQ(baseline.sample_vehicle_measurements(std::vector<double>(12,0.)),
                assumed.sample_vehicle_measurements(std::vector<double>(12,0.)));
    SimVehicleSystemMultiInterfaceHardware noisy;
    noisy.use_disturbance_ekf_=true;
    noisy.node_topics_interface_=std::make_shared<rclcpp::Node>("noise_changed",
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("sim_sensor_noise_std",std::vector<double>(7,.2)),
        rclcpp::Parameter("sim_raw_imu_noise_std",std::vector<double>(6,.3))}));
    noisy.configure_estimator_noise();
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(noisy.sensor_R_-baseline.sensor_R_)),0.);
    for(const auto& name: {"depth_attitude_measurement_variances", "raw_imu_measurement_variances", "dvl_measurement_covariance"}) {
      SimVehicleSystemMultiInterfaceHardware invalid;
    invalid.use_disturbance_ekf_=true;
      invalid.node_topics_interface_=std::make_shared<rclcpp::Node>("invalid_assumed_noise",
        rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter(name,std::vector<double>{-1.})}));
      EXPECT_THROW(invalid.configure_estimator_noise(),std::invalid_argument);
    }
  }

  static void correlated_dvl() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h;
    h.use_disturbance_ekf_=true;
    const std::vector<double> covariance{.0001,.00004,-.00002,.00004,.0002,.00003,-.00002,.00003,.0003};
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("correlated_dvl_test",
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("sim_sensor_rates_hz",std::vector<double>{0.,0.,0.}),
        rclcpp::Parameter("sim_sensor_noise_enabled",true),
        rclcpp::Parameter("sim_dvl_covariance",covariance)}));
    h.configure_estimator_noise();
    std::array<double,9> empirical{};
    for(int n=0;n<100000;++n) {
      const auto y=h.sample_vehicle_measurements(std::vector<double>(12,0.));
      for(int i=0;i<3;++i)for(int j=0;j<3;++j)empirical[3*i+j]+=y[4+i]*y[4+j];
    }
    for(int i=0;i<3;++i)for(int j=0;j<3;++j) {
      EXPECT_DOUBLE_EQ(double(h.R_(4+i,4+j)),i==j ? 1e-6 : 0.);
      EXPECT_NEAR(empirical[3*i+j]/100000.,covariance[3*i+j],
        .02*std::sqrt(covariance[3*i+i]*covariance[3*j+j]));
    }
    SimVehicleSystemMultiInterfaceHardware invalid;
    invalid.use_disturbance_ekf_=true;
    invalid.node_topics_interface_=std::make_shared<rclcpp::Node>("invalid_dvl_covariance_test",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("sim_dvl_covariance",std::vector<double>(9,0.))}));
    EXPECT_THROW(invalid.configure_estimator_noise(),std::invalid_argument);
  }
  static void multirate() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h;
    h.use_disturbance_ekf_=true;
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("multirate_sensor_test",
      rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("sim_sensor_rates_hz",std::vector<double>{10.,100.,7.}),
        rclcpp::Parameter("sim_sensor_noise_std",std::vector<double>(7,0.))}));
    h.configure_estimator_noise();h.reset_vehicle_estimators();
    const std::string dir=TEST_CASADI_DIR;
    h.estimator_predict_=casadi::external("disturbance_ekf_predict",dir+"/libdisturbanceEKF_next.so");
    h.estimator_covariance_predict_=casadi::external("disturbance_ekf_predict_covariance",dir+"/libdisturbanceEKF_next.so");
    h.estimator_correct_=casadi::external("disturbance_ekf_correct",dir+"/libdisturbanceEKF_next.so");
    h.sensor_correct_=casadi::external("disturbance_ekf_sensor_correct",dir+"/libdisturbanceEKF_next.so");
    h.physical_sensor_model_=casadi::external("vehicle_sensor_model",dir+"/libdisturbanceEKF_next.so");
    h.utils_service.uv_Exkalman_update=casadi::external("disturbance_ekf_update",dir+"/libdisturbanceEKF_next.so");
    std::vector<double> truth(12,0.);truth[2]=2.;
    std::array<int,7> count{};
    std::array<double,7> previous{};
    for(int n=0;n<2000;++n) {
      truth[2]+=.001;truth[6]+=.0001;
      const auto y=h.sample_vehicle_measurements(truth,.005);
      for(int i=0;i<7;++i) {
        if(h.sensor_new_[i]) {++count[i]; EXPECT_DOUBLE_EQ(y[i],truth[i+2]);}
        else EXPECT_DOUBLE_EQ(y[i],previous[i]);
      }
      previous=y;
    }
    // Initial sample plus samples on each 0.1/0.01/1/7 second deadline.
    EXPECT_EQ(count[0],101);EXPECT_EQ(count[1],1001);EXPECT_EQ(count[4],71);
    for(int i=1;i<4;++i)EXPECT_EQ(count[i],count[1]);
    for(int i=4;i<7;++i)EXPECT_EQ(count[i],count[4]);
    // Exercise production read(): absent measurements must give prediction only,
    // including covariance, and a repeated read must do nothing.
    h.sim_step_=1.;h.hw_vehicle_struct.sim_period=.005;h.estimator_completed_dt_=.005;
    h.sensor_new_.fill(0.);
    h.x_est_(2)=2.;h.x_est_(6)=.2;
    const auto prior=h.estimator_predict_(std::vector<DM>{h.x_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.005});
    const auto continuous_prior=casadi_reach_alpha_5::predict_disturbance_covariance(
        h.estimator_covariance_predict_,h.x_est_,h.P_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.005,h.Q_);
    const DM expected_P=continuous_prior[1];
    ASSERT_EQ(h.read(rclcpp::Time(1),rclcpp::Duration::from_seconds(.005)),hardware_interface::return_type::OK);
    EXPECT_NEAR(double(DM::norm_inf(h.x_est_-prior[0])),0.,1e-12);
    EXPECT_NEAR(double(DM::norm_inf(h.P_est_-expected_P)),0.,1e-12);
    const auto corrected=h.x_est_;
    h.read(rclcpp::Time(2),rclcpp::Duration::from_seconds(.005));
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.x_est_-corrected)),0.);
    // With all measurements fresh, the split path matches the existing export.
    h.sensor_new_.fill(1.);h.sim_step_=2.;
    h.hw_vehicle_struct.depth_from_pressure2=2.001;
    DM y=DM::zeros(7,1);y(0)=2.001;
    const auto next_prior=casadi_reach_alpha_5::predict_disturbance_covariance(
        h.estimator_covariance_predict_,h.x_est_,h.P_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.005,h.Q_);
    const auto expected=h.utils_service.uv_Exkalman_update(std::vector<DM>{
      h.x_est_,h.P_est_,h.estimator_applied_input_,h.estimator_nominal_parameters_,.005,y,next_prior[3],h.R_});
    h.read(rclcpp::Time(3),rclcpp::Duration::from_seconds(.005));
    EXPECT_NEAR(double(DM::norm_inf(h.x_est_-expected[0])),0.,1e-9);
    EXPECT_NEAR(double(DM::norm_inf(h.P_est_-expected[1])),0.,1e-9);
    // Preserve completed plant dt, not the telemetry period of a paused write.
    for (bool read_while_paused : {true, false}) {
      h.sim_step_ += 1.;
      const double completed_step=h.sim_step_;
      h.estimator_completed_dt_=.005;
      h.sensor_new_.fill(0.);h.raw_imu_new_.fill(0.);
      const auto expected_pause_prior=casadi_reach_alpha_5::predict_disturbance_covariance(
          h.estimator_covariance_predict_,h.x_est_,h.P_est_,h.estimator_applied_input_,
          h.estimator_nominal_parameters_,.005,h.Q_);
      h.commands_held_=h.dynamics_paused_=true;
      ASSERT_EQ(h.write(rclcpp::Time(4),rclcpp::Duration::from_seconds(.2)),hardware_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(h.hw_vehicle_struct.sim_period,.2);
      EXPECT_DOUBLE_EQ(h.estimator_completed_dt_,.005);
      EXPECT_DOUBLE_EQ(h.sim_step_,completed_step);
      if(read_while_paused) {
        ASSERT_EQ(h.read(rclcpp::Time(5),rclcpp::Duration::from_seconds(.1)),hardware_interface::return_type::OK);
        EXPECT_DOUBLE_EQ(h.estimator_step_,completed_step);
      }
      h.commands_held_=h.dynamics_paused_=false;
      if(!read_while_paused) {
        ASSERT_EQ(h.write(rclcpp::Time(6),rclcpp::Duration::from_seconds(.3)),hardware_interface::return_type::OK);
        EXPECT_DOUBLE_EQ(h.sim_step_,completed_step);
      }
      ASSERT_EQ(h.read(rclcpp::Time(7),rclcpp::Duration::from_seconds(.1)),hardware_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(h.estimator_step_,completed_step);
      EXPECT_NEAR(double(DM::norm_inf(h.x_est_-expected_pause_prior[0])),0.,1e-12);
      EXPECT_NEAR(double(DM::norm_inf(h.P_est_-expected_pause_prior[1])),0.,1e-12);
    }
    for (double invalid_dt : {0., -.005}) {
      const auto step = h.sim_step_;
      const DM state = h.x_est_;
      const auto energy = h.control_energy_;
      EXPECT_EQ(h.write(rclcpp::Time(8), rclcpp::Duration::from_seconds(invalid_dt)),
                hardware_interface::return_type::ERROR);
      EXPECT_EQ(h.sim_step_, step);
      EXPECT_EQ(double(DM::norm_inf(h.x_est_-state)), 0.);
      EXPECT_EQ(h.control_energy_, energy);
    }
    const auto before=h.sensor_sample_time_;
    h.sample_vehicle_measurements(truth,.7);
    EXPECT_GT(h.sensor_sample_time_[2],before[2]); // one sample, no fabricated catch-up
    EXPECT_THROW(h.sample_vehicle_measurements(truth,0.),std::invalid_argument);
    h.sensor_elapsed_=0.;h.sensor_next_sample_.fill(0.);
    h.sensor_rates_={10.,200.,10.};
    int imu_samples=0;
    for(int i=0;i<2000;++i) {
      const double jitter=(i%4==0 || i%4==3) ? -1e-6 : 1e-6;
      h.sample_vehicle_measurements(truth,.005+jitter);
      imu_samples+=int(h.sensor_new_[1]);
    }
    EXPECT_EQ(imu_samples,2000); // same-rate sampling must not alias timing jitter

  }
  static void sensor_noise() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h, repeat;
    h.use_disturbance_ekf_=repeat.use_disturbance_ekf_=true;
    auto options=rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("sim_sensor_rates_hz",std::vector<double>{0.,0.,0.}),
        rclcpp::Parameter("sim_sensor_noise_enabled",true),
        rclcpp::Parameter("sim_sensor_noise_seed",42),
        rclcpp::Parameter("sim_sensor_noise_std",std::vector<double>{.01,.002,.003,.004,.005,.006,.007})});
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("sensor_noise_test",options);
    repeat.node_topics_interface_=std::make_shared<rclcpp::Node>("sensor_noise_repeat_test",options);
    h.configure_estimator_noise();repeat.configure_estimator_noise();
    const std::vector<double> truth{0.,0.,2.,.1,-.2,3.2,.3,-.4,.5,0.,0.,0.};
    std::array<double,7> sum{},square{};
    for(int n=0;n<50000;++n) {
      const auto y=h.sample_vehicle_measurements(truth);
      const auto same=repeat.sample_vehicle_measurements(truth);
      for(int i=0;i<7;++i) {
        EXPECT_DOUBLE_EQ(y[i],same[i]);
        const double e=y[i]-truth[i+2];sum[i]+=e;square[i]+=e*e;
      }
    }
    for(int i=0;i<7;++i) {
      EXPECT_NEAR(sum[i]/50000.,0.,h.sensor_noise_std_[i]*.025);
      EXPECT_NEAR(square[i]/50000.,h.sensor_noise_std_[i]*h.sensor_noise_std_[i],h.sensor_noise_std_[i]*h.sensor_noise_std_[i]*.025);
      EXPECT_DOUBLE_EQ(double(h.R_(i,i)),1e-6);
    }
    // Switching injection preserves tuning and the seeded sampling sequence.
    const DM original_R=h.R_, original_sensor_R=h.sensor_R_;
    const auto rates=h.sensor_rates_;
    h.sensor_noise_requested_.store(false);
    EXPECT_DOUBLE_EQ(h.sensor_noise_enabled_,1.);
    for(int n=0;n<20;++n) {
      const auto ideal=h.sample_vehicle_measurements(truth);
      repeat.sample_vehicle_measurements(truth);
      for(int i=0;i<7;++i) EXPECT_DOUBLE_EQ(ideal[i],truth[i+2]);
    }
    EXPECT_DOUBLE_EQ(h.sensor_noise_enabled_,0.);
    EXPECT_DOUBLE_EQ(h.apply_sensor_noise(.123),0.);
    EXPECT_EQ(h.sensor_rates_,rates);
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.R_-original_R)),0.);
    EXPECT_DOUBLE_EQ(double(DM::norm_inf(h.sensor_R_-original_sensor_R)),0.);
    h.sensor_noise_requested_.store(true);
    EXPECT_EQ(h.sample_vehicle_measurements(truth),repeat.sample_vehicle_measurements(truth));
    EXPECT_DOUBLE_EQ(h.apply_sensor_noise(.123),.123);
    // No sensor sample modifies the physical-state input.
    EXPECT_DOUBLE_EQ(truth[2],2.); EXPECT_DOUBLE_EQ(truth[5],3.2);
    for (const auto &bad:std::vector<std::vector<double>>{
        std::vector<double>(6,.1),std::vector<double>(7,-.1),
        std::vector<double>(7,std::numeric_limits<double>::quiet_NaN())}) {
      SimVehicleSystemMultiInterfaceHardware invalid;
    invalid.use_disturbance_ekf_=true;
      invalid.node_topics_interface_=std::make_shared<rclcpp::Node>("invalid_sensor_test",
          rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("sim_sensor_noise_std",bad)}));
      EXPECT_THROW(invalid.configure_estimator_noise(),std::invalid_argument);
    }
  }
  static void ideal_sensor_wrench_tracking() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h;
    h.use_disturbance_ekf_=true;
    h.node_topics_interface_=std::make_shared<rclcpp::Node>("ideal_sensor_wrench_test",
        rclcpp::NodeOptions().parameter_overrides({
          rclcpp::Parameter("sim_sensor_noise_std",std::vector<double>(7,0.0)),
          // This ideal-sensor test deliberately assumes ideal measurements too.
          rclcpp::Parameter("depth_attitude_measurement_variances",std::vector<double>(4,1e-18)),
          rclcpp::Parameter("dvl_measurement_covariance",std::vector<double>{1e-18,0.,0.,0.,1e-18,0.,0.,0.,1e-18})}));
    h.configure_estimator_noise();
    h.reset_vehicle_estimators();
    const std::string dir=TEST_CASADI_DIR;
    auto plant=casadi::external("Vnext_reg",dir+"/libUV_xnext.so");
    auto update=casadi::external("disturbance_ekf_update",dir+"/libdisturbanceEKF_next.so");
    DM state=DM::zeros(12,1); state(2)=2.;
    DM estimated=DM::vertcat({state,DM::zeros(6,1)}), covariance=h.P_est_;
    DM input=DM::zeros(6,1);
    double squared_error=0.; int count=0;
    for (int i=0;i<2000;++i) {
      const double dt=.005, t=i*dt;
      const double force=std::sin(2.*t), torque=.1*std::sin(.7*t);
      DM load=DM::zeros(6,1); load(0)=force; load(4)=torque-.2*force;
      state=plant(std::vector<DM>{state,input,h.estimator_nominal_parameters_,dt,load})[0];
      const auto result=update(std::vector<DM>{estimated,covariance,input,
          h.estimator_nominal_parameters_,dt,state(casadi::Slice(2,9)),h.Q_*dt,h.R_});
      estimated=result[0];covariance=result[1];
      for (const auto &value:result)
        for (double v:value.nonzeros()) ASSERT_TRUE(std::isfinite(v));
      if(i>400) {
        const double error=double(estimated(16))+.2*double(estimated(12))-torque;
        squared_error+=error*error; ++count;
      }
    }
    EXPECT_LT(std::sqrt(squared_error/count),.005); // N m at the offset load origin.
  }
  static void run() {
    using casadi::DM;
    SimVehicleSystemMultiInterfaceHardware h;h.use_disturbance_ekf_=true;
    h.reset_vehicle_estimators();h.x_est_(2)=1.;h.x_est_(6)=.5;h.x_est_(12)=8.;
    h.ekf_process_covariance_=DM::eye(18)*.001;h.ekf_measurement_covariance_=DM::eye(7)*.001;
    const DM nominal=h.estimator_nominal_parameters_;h.vehicle_parameters_new={DM(123.)};
    SimVehicleSystemMultiInterfaceHardware::Identification candidate;candidate.retained_available=candidate.retained_valid=true;
    h.receive_retained_model(candidate);h.apply_retained_model();
    EXPECT_EQ(double(h.x_est_(12)),8.);EXPECT_FALSE(h.pending_retained_model_);
    msg::ActiveModel m;m.state_estimator="disturbance_ekf";
    for(int i=0;i<33;++i)m.vehicle_parameters[i]=double(nominal(i));
    m.vehicle_parameters[0]*=1.5;
    const DM navigation=h.x_est_(casadi::Slice(0,12));h.apply_active_model(m);
    EXPECT_EQ(double(DM::norm_inf(h.x_est_(casadi::Slice(0,12))-navigation)),0.);
    EXPECT_EQ(double(h.x_est_(12)),0.);EXPECT_EQ(double(h.P_est_(12,12)),1.);
    EXPECT_EQ(double(h.estimator_nominal_parameters_(0)),m.vehicle_parameters[0]);
    EXPECT_EQ(double(h.vehicle_parameters_new[0]),123.);
    h.reset_vehicle_estimators();
    EXPECT_EQ(double(h.estimator_nominal_parameters_(0)),m.vehicle_parameters[0]);
  }
};
}
TEST(VehiclePartialFeedback, ActiveRegistryModelPreservesNavigationPlantAndResetBaseline) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::run();
  rclcpp::shutdown();
}

TEST(VehiclePartialFeedback, IdealSimulationSensorWrenchTracking) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::ideal_sensor_wrench_tracking();
  rclcpp::shutdown();
}

TEST(VehiclePartialFeedback, SimulationSensorNoiseCovarianceAndSeed) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::sensor_noise();
  rclcpp::shutdown();
}

TEST(VehiclePartialFeedback, HardwareSensorCovarianceAndPressureReference) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::covariance_and_pressure();
  rclcpp::shutdown();
}
TEST(VehiclePartialFeedback, MultiRateMeasurementConsumption) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::multirate();
  rclcpp::shutdown();
}

TEST(VehiclePartialFeedback, FullSimulatedDvlCovariance) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::correlated_dvl();
  rclcpp::shutdown();
}

TEST(VehiclePartialFeedback, FullWrenchProcessCovariance) {
    const std::vector<double> diagonal(6,0.01);
    auto expected=casadi::DM::diag(casadi::DM(diagonal));
    expected(0,4)=expected(4,0)=0.003;
    std::vector<double> full(36);
    for(int i=0;i<6;++i)for(int j=0;j<6;++j)full[6*i+j]=double(expected(i,j));
    const auto actual=casadi_reach_alpha_5::wrench_process_covariance(full,diagonal);
    EXPECT_DOUBLE_EQ(double(casadi::DM::norm_inf(actual-expected)),0.);
    EXPECT_DOUBLE_EQ(double(casadi_reach_alpha_5::wrench_process_covariance({},diagonal)(0,0)),.01);
    EXPECT_THROW(casadi_reach_alpha_5::wrench_process_covariance({1.},diagonal),std::invalid_argument);
    full[0]=-1.;
    EXPECT_THROW(casadi_reach_alpha_5::wrench_process_covariance(full,diagonal),std::invalid_argument);
    full[0]=.01;full[4]=.004;
    EXPECT_THROW(casadi_reach_alpha_5::wrench_process_covariance(full,diagonal),std::invalid_argument);
}

TEST(VehiclePartialFeedback, ContinuousNoisePredictionSubsteps) {
    using casadi::DM;
    const auto function=casadi::external("disturbance_ekf_predict_covariance",
        std::string(TEST_CASADI_DIR)+"/libdisturbanceEKF_next.so");
    const auto nominal=casadi::external("disturbance_ekf_predict",
        std::string(TEST_CASADI_DIR)+"/libdisturbanceEKF_next.so");
    DM x=DM::zeros(18,1);x(2)=2.;x(6)=.1;
    const DM P=DM::eye(18)*.001, u=DM::zeros(6,1);
    const DM parameters(ros2_control_blue_reach_5::default_nominal_vehicle_parameters());
    DM Q=DM::zeros(18,18);
    for(int i=12;i<18;++i)Q(i,i)=.0007;
    const auto result=casadi_reach_alpha_5::predict_disturbance_covariance(
        function,x,P,u,parameters,.05,Q);
    const auto expected=nominal(std::vector<DM>{x,u,parameters,.05});
    EXPECT_NEAR(double(DM::norm_inf(result[0]-expected[0])),0.,1e-10);
    const DM reconstructed=DM::mtimes(std::vector<DM>{result[2],P,result[2].T()})+result[3];
    EXPECT_NEAR(double(DM::norm_inf(result[1]-reconstructed)),0.,1e-12);
    EXPECT_GT(double(DM::norm_inf(result[3](casadi::Slice(6,12),casadi::Slice(12,18)))),0.);
    EXPECT_THROW(casadi_reach_alpha_5::predict_disturbance_covariance(
        function,x,P,u,parameters,0.,Q),std::invalid_argument);
    EXPECT_THROW(casadi_reach_alpha_5::predict_disturbance_covariance(
        function,x,P,u,parameters,std::numeric_limits<double>::quiet_NaN(),Q),std::invalid_argument);
}

TEST(VehiclePartialFeedback, AdaptationRejectsFullCovarianceOverride) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::adaptation_configuration();
  rclcpp::shutdown();
}


TEST(VehiclePartialFeedback, IndependentMeasurementNoiseAssumptions) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::independent_measurement_noise();
  rclcpp::shutdown();
}

TEST(VehicleSensorMounts, UrdfChainAndFrameConversion) {
  using ros2_control_blue_reach_5::VehicleSensorMounts;
  const std::string xml = R"(<robot name="sensor_test">
    <link name="r_base_link"/><link name="r_imu_link"/><link name="mount"/>
    <link name="r_dvl_link"/><link name="r_pressure_link"/>
    <joint name="imu" type="fixed"><parent link="r_base_link"/><child link="r_imu_link"/>
      <origin xyz="0 0 0"/></joint>
    <joint name="mount" type="fixed"><parent link="r_base_link"/><child link="mount"/>
      <origin xyz="-0.06 0 -0.105" rpy="0 0 1.5707963267948966"/></joint>
    <joint name="dvl" type="fixed"><parent link="mount"/><child link="r_dvl_link"/></joint>
    <joint name="pressure" type="fixed"><parent link="r_base_link"/><child link="r_pressure_link"/>
      <origin xyz="-0.15 0 0.12"/></joint>
  </robot>)";
  const auto mounts = VehicleSensorMounts::from_urdf(xml,"r_");
  EXPECT_DOUBLE_EQ(mounts.offsets[3],-.06);
  EXPECT_DOUBLE_EQ(mounts.offsets[5],.105);
  EXPECT_DOUBLE_EQ(mounts.offsets[8],-.12);
  const Eigen::Vector3d v = mounts.dvl_to_body * Eigen::Vector3d::UnitX();
  EXPECT_NEAR(v[0],0.,1e-12); EXPECT_NEAR(v[1],-1.,1e-12);
  EXPECT_THROW(VehicleSensorMounts::from_urdf(xml,"missing_"),std::invalid_argument);
}

TEST(VehicleSensorMounts, SimulationSamplesAtSensorOrigins) {
  ros2_control_blue_reach_5::SimEstimatorTestAccess::displaced_sensor_sampling();
}

TEST(VehicleSensorMounts, ResetAndRotatedDvlUseSensorFrames) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::sensor_reset_and_rotated_dvl();
  rclcpp::shutdown();
}

TEST(VehicleCommands, ExplicitCommandsAreIndependentOfDvlObserverValidity) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::command_forwarding_without_dvl();
  rclcpp::shutdown();
}

TEST(VehicleKinematicFilter, MatchesOriginalWorkingBinary) {
  using casadi::DM;
  using namespace ros2_control_blue_reach_5;
  const auto restored=make_kinematic_vehicle_filter();
  const auto original=casadi::external("ekf_update",std::string(TEST_CASADI_DIR)+"/libEKF_next.so");
  const auto Q=kinematic_vehicle_process_covariance();
  const auto R=kinematic_vehicle_measurement_covariance();
  for(int i=0;i<18;++i) EXPECT_DOUBLE_EQ(double(Q(i,i)),i<12 ? .001 : 0.);
  for(int i=0;i<7;++i) EXPECT_DOUBLE_EQ(double(R(i,i)),i==0 ? .01 : .005);
  std::mt19937 random(931);
  std::uniform_real_distribution<double> sample(-.4,.4);
  for(int trial=0;trial<40;++trial) {
    DM x=DM::zeros(18,1),raw=DM::zeros(7,1),B=DM::zeros(18,18);
    for(int i=0;i<18;++i) x(i)=sample(random);
    for(int i=0;i<7;++i) raw(i)=sample(random);
    for(int i=0;i<18;++i)for(int j=0;j<18;++j)B(i,j)=sample(random);
    const DM P=trial==0 ? kinematic_vehicle_initial_covariance() :
        DM::mtimes(B,B.T())*.001+DM::eye(18)*.001;
    const double dt=.005+.001*trial;
    const auto expected=original(std::vector<DM>{x,P,dt,raw,Q,R});
    DM canonical=raw;canonical(2)=-double(raw(2));canonical(3)=-double(raw(3));
    const auto actual=restored(std::vector<DM>{x,P,dt,canonical,Q,R,DM::ones(7,1)});
    EXPECT_LT(double(DM::norm_inf(actual[0]-expected[0])),1e-11);
    EXPECT_LT(double(DM::norm_inf(actual[1]-expected[1])),1e-11);
  }
}

TEST(VehicleKinematicFilter, MissingDvlIsNotAZeroVelocityObservation) {
  using casadi::DM;
  using namespace ros2_control_blue_reach_5;
  const auto filter=make_kinematic_vehicle_filter();
  DM x=DM::zeros(18,1);x(6)=.3;x(12)=.4;
  DM y=DM::zeros(7,1),mask=DM::ones(7,1);
  for(int i=4;i<7;++i) {y(i)=std::numeric_limits<double>::quiet_NaN();mask(i)=0.;}
  const DM P=kinematic_vehicle_initial_covariance();
  const auto Q=kinematic_vehicle_process_covariance();
  const auto R=kinematic_vehicle_measurement_covariance();
  const auto partial=filter(std::vector<DM>{x,P,.2,y,Q,R,mask});
  EXPECT_NEAR(double(partial[0](6)),.38,1e-12);
  EXPECT_NEAR(double(partial[0](12)),.4,1e-12);
  for(const auto &out:partial)for(double value:out.nonzeros())EXPECT_TRUE(std::isfinite(value));
  const auto all_missing=filter(std::vector<DM>{x,P,.2,
      DM::ones(7,1)*std::numeric_limits<double>::quiet_NaN(),Q,R,DM::zeros(7,1)});
  EXPECT_NEAR(double(all_missing[0](0)),.3*.2+.5*.4*.2*.2,1e-12);
  EXPECT_NEAR(double(all_missing[0](6)),.38,1e-12);
  EXPECT_NEAR(double(all_missing[0](12)),.4,1e-12);
  EXPECT_GT(double(all_missing[1](6,6)),double(P(6,6)));
  // A later genuine zero-velocity measurement must change the predicted value.
  const auto measured_zero=filter(std::vector<DM>{x,P,.2,DM::zeros(7,1),Q,R,DM::ones(7,1)});
  EXPECT_LT(double(measured_zero[0](6)),double(partial[0](6)));
}

TEST(VehicleKinematicFilter, HardwareReadUsesLegacyAccelerationStatesByDefault) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::legacy_read();
  rclcpp::shutdown();
}

TEST(VehicleKinematicFilter, SimulatedFeedbackDefaultsToLegacyWithoutChangingSensors) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::SimEstimatorTestAccess::legacy_default_feedback();
  rclcpp::shutdown();
}

TEST(VehicleKinematicFilter, HardwareLegacyReadContinuesAfterElapsedGap) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::legacy_elapsed_motion();
  rclcpp::shutdown();
}

TEST(VehicleKinematicFilter, ExportedWrenchVariancesNeverAliasAccelerationCovariance) {
  rclcpp::init(0,nullptr);
  ros2_control_blue_reach_5::HardwareEstimatorTestAccess::variance_export_contract();
  ros2_control_blue_reach_5::SimEstimatorTestAccess::variance_export_contract();
  rclcpp::shutdown();
}
