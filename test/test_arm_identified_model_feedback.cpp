#include "ros2_control_blue_reach_5/nominal_arm_parameters.hpp"
#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"
#include "ros2_control_blue_reach_5/sim_reach_system_multi_interface.hpp"
#include <gtest/gtest.h>

namespace ros2_control_blue_reach_5 {
struct ArmEstimatorTestAccess {
  using Hardware=SimReachSystemMultiInterfaceHardware;
  static void initialize(Hardware &h) {
    h.info_.hardware_parameters["state_estimator"]="disturbance_ekf";
    ASSERT_TRUE(h.select_state_estimator());
    h.info_.joints.resize(5);h.hw_joint_struct_.resize(5);
    for(auto &j:h.hw_joint_struct_){j.limits_.position_min=-100;j.limits_.position_max=100;}
    h.reset_joint_estimators();
    h.manipulator_parameters_=pack_manipulator_dynamics(default_manipulator_dynamics());
    h.endeffector_mass_=300.;
    for(int j=0;j<8;++j)h.arm_x_est_(j)=.03*(j+1);
    h.arm_P_est_=casadi::DM::eye(12)*.4;h.arm_P_est_(0,4)=h.arm_P_est_(4,0)=.02;
  }
  static msg::ActiveModel model(Hardware &h) {
    msg::ActiveModel m;m.robot_prefix="robot_1_";m.revision=10;m.sha256=std::string(64,'a');
    m.state_estimator="disturbance_ekf";m.vehicle_calibrated=m.arm_calibrated=m.gripper_calibrated=true;
    auto v=default_nominal_vehicle_parameters();std::copy(v.begin(),v.end(),m.vehicle_parameters.begin());
    for(int i=0;i<81;++i)m.arm_parameters[i]=double(h.estimator_nominal_parameters_(i));
    for(int j=0;j<4;++j){m.arm_parameters[j]*=1.2;for(int k=0;k<3;++k)m.arm_parameters[4+3*j+k]*=1.2;
      for(int k=0;k<6;++k)m.arm_parameters[16+6*j+k]*=1.2;}
    m.gripper_parameters={320.,380.,20.};return m;
  }
  static void handover() {
    Hardware h;initialize(h);auto m=model(h);ActiveModelEndpoint::validate(m,"robot_1_",true,false);
    const auto x=h.arm_x_est_,P=h.arm_P_est_;const auto plant=h.manipulator_parameters_;
    h.arm_x_est_(8)=.7;h.apply_active_model(m);
    for(int j=0;j<8;++j){EXPECT_EQ(double(h.arm_x_est_(j)),double(x(j)));for(int k=0;k<8;++k)EXPECT_EQ(double(h.arm_P_est_(j,k)),double(P(j,k)));}
    EXPECT_EQ(double(h.arm_x_est_(8)),0.);
    for(int i=0;i<81;++i){EXPECT_EQ(h.estimator_model_readback_[i],m.arm_parameters[i]);EXPECT_EQ(double(h.manipulator_parameters_[i]),double(plant[i]));}
    h.arm_x_est_(8)=.7;h.apply_identified_models();EXPECT_EQ(double(h.arm_x_est_(8)),.7);
    h.reset_joint_estimators();
    for(int i=0;i<81;++i)EXPECT_EQ(h.estimator_model_readback_[i],m.arm_parameters[i]);
    EXPECT_EQ(h.gripper_model_readback_[0],320.);
  }
  static void no_bypass() {
    Hardware h;initialize(h);const auto before=h.estimator_nominal_parameters_;
    Hardware::ArmIdentification candidate;candidate.retained_valid=true;candidate.subsystem="arm";candidate.retained_parameters.assign(48,1.);
    h.receive_identified_model(candidate);h.apply_identified_models();
    EXPECT_FALSE(h.pending_identified_models_[0]);
    EXPECT_EQ(double(casadi::DM::norm_inf(h.estimator_nominal_parameters_-before)),0.);
    h.disturbance_estimator_enabled_=false;h.receive_identified_model(candidate);EXPECT_FALSE(h.pending_identified_models_[0]);
  }
  static void gripper() {
    Hardware h;initialize(h);h.x_est_list_[4](0)=.01;h.x_est_list_[4](1)=.02;
    h.P_est_list_[4](0,1)=h.P_est_list_[4](1,0)=.0002;
    auto P=h.P_est_list_[4];auto m=model(h);h.apply_active_model(m);
    EXPECT_EQ(h.identification_ack_[3],1.);EXPECT_EQ(h.gripper_observer_.x[0],.01);EXPECT_EQ(h.gripper_observer_.x[1],.02);
    for(int i=0;i<2;++i)for(int j=0;j<2;++j)EXPECT_EQ(h.gripper_observer_.covariance(i,j),double(P(i,j)));
    EXPECT_EQ(h.gripper_observer_.model[0],320.);EXPECT_EQ(h.endeffector_mass_,300.);
  }
  static void switch_mode() {
    Hardware h;initialize(h);h.disturbance_estimator_enabled_=false;
    for(int j=0;j<4;++j){h.x_est_list_[j](0)=.1*j;h.x_est_list_[j](1)=.2*j;}
    auto m=model(h);h.apply_active_model(m);
    for(int j=0;j<4;++j){EXPECT_EQ(double(h.arm_x_est_(j)),.1*j);EXPECT_EQ(double(h.arm_x_est_(4+j)),.2*j);}
    h.arm_x_est_(0)=.7;m.state_estimator="kinematic_kalman";h.apply_active_model(m);
    EXPECT_FALSE(h.disturbance_estimator_enabled_);EXPECT_EQ(double(h.x_est_list_[0](0)),.7);
  }
};
}
TEST(IdentifiedArmEKF, RegistryHandoverPreservesJointMarginalPlantAndResetBaseline){ros2_control_blue_reach_5::ArmEstimatorTestAccess::handover();}
TEST(IdentifiedArmEKF, IdentifierMessagesCannotBypassRegistry){ros2_control_blue_reach_5::ArmEstimatorTestAccess::no_bypass();}
TEST(IdentifiedArmEKF, RegistryGripperHandoverPreservesMarginalAndPlant){ros2_control_blue_reach_5::ArmEstimatorTestAccess::gripper();}
TEST(IdentifiedArmEKF, RuntimeEstimatorSwitchPreservesJointPositionVelocity){ros2_control_blue_reach_5::ArmEstimatorTestAccess::switch_mode();}

TEST(IdentifiedArmEKF, GripperPhysicsPredictionAndContacts) {
  using uvms::arm_identification::GripperObserver;
  GripperObserver filter;
  filter.handover(Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity() * .001,
                  Eigen::Vector3d(2, 0, 0));
  // Constant 4-unit effort / mass 2 gives exactly q=.01, v=.2 after .1 s.
  filter.update(.1, 4, Eigen::Vector2d(.01, .2),
                Eigen::Matrix2d::Identity() * .01, false);
  EXPECT_NEAR(filter.x[0], .01, 1e-12);
  EXPECT_NEAR(filter.x[1], .2, 1e-12);
  EXPECT_NEAR(filter.acceleration(4), 2, 1e-12);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(filter.covariance);
  EXPECT_GT(eig.eigenvalues().minCoeff(), 0);
  filter.x[2] = .3;
  filter.update(.1, 4, Eigen::Vector2d(.02, 0),
                Eigen::Matrix2d::Identity() * .01, true);
  EXPECT_EQ(filter.x[0], .02);
  EXPECT_EQ(filter.x[1], 0);
  EXPECT_EQ(filter.x[2], .3);
}
