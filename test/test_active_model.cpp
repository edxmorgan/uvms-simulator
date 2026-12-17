#include "ros2_control_blue_reach_5/active_model.hpp"
#include "ros2_control_blue_reach_5/nominal_arm_parameters.hpp"
#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"
#include <gtest/gtest.h>
#include <future>
#include <thread>
using namespace ros2_control_blue_reach_5;
namespace {
msg::ActiveModel model(uint64_t revision = 1) {
  msg::ActiveModel message;
  message.robot_prefix = "robot_1_";
  message.revision = revision;
  message.sha256 = std::string(64, 'a');
  message.state_estimator = "kinematic_kalman";

  const auto vehicle_parameters = default_nominal_vehicle_parameters();
  std::copy(vehicle_parameters.begin(), vehicle_parameters.end(), message.vehicle_parameters.begin());
  const auto arm_parameters = casadi::DM::vertcat(pack_manipulator_dynamics(default_manipulator_dynamics()));
  for (std::size_t i = 0; i < message.arm_parameters.size(); ++i) {
    message.arm_parameters[i] = static_cast<double>(arm_parameters(i));
  }
  message.gripper_parameters = {300., 400., 0.};
  return message;
}
}
TEST(ActiveModel, CommitAcknowledgesAppliedBoundaryRatherThanReceipt) {
  ActiveModelEndpoint endpoint;endpoint.identity("robot_1_",false,false);
  srv::SetActiveModel::Request request;request.operation="prepare";request.model=model();
  srv::SetActiveModel::Response staged;endpoint.handle(request,staged);ASSERT_TRUE(staged.success)<<staged.message;
  EXPECT_EQ(staged.model.revision,0u);
  request.operation="commit";
  auto future=std::async(std::launch::async,[&]{srv::SetActiveModel::Response r;endpoint.handle(request,r);return r;});
  bool applied=false;const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(1);
  while(!applied && std::chrono::steady_clock::now()<deadline) {
    endpoint.apply_pending([&](const msg::ActiveModel&m){EXPECT_EQ(m,request.model);applied=true;});
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto result=future.get();EXPECT_TRUE(applied);EXPECT_TRUE(result.success)<<result.message;EXPECT_EQ(result.model,request.model);
  srv::SetActiveModel::Response duplicate;endpoint.handle(request,duplicate);EXPECT_TRUE(duplicate.success);
}
TEST(ActiveModel, InvalidUnsupportedAndUnpreparedModelsCannotCommit) {
  ActiveModelEndpoint endpoint;endpoint.identity("robot_1_",false,false);
  srv::SetActiveModel::Request r;r.operation="prepare";r.model=model();r.model.vehicle_parameters[0]=-1;
  srv::SetActiveModel::Response out;endpoint.handle(r,out);EXPECT_FALSE(out.success);
  r.model=model();r.model.state_estimator="disturbance_ekf";endpoint.handle(r,out);EXPECT_TRUE(out.success);
  ActiveModelEndpoint hardware_endpoint;hardware_endpoint.identity("robot_1_",false,true,false);
  r.model.vehicle_hardware=true;hardware_endpoint.handle(r,out);EXPECT_FALSE(out.success);
  r.model=model();r.operation="commit";endpoint.handle(r,out);EXPECT_FALSE(out.success);
  r.operation="prepare";r.model.robot_prefix="other_";endpoint.handle(r,out);EXPECT_FALSE(out.success);
  r.model=model();r.model.arm_parameters[0]=-1;endpoint.handle(r,out);EXPECT_FALSE(out.success);
}
TEST(ActiveModel, AbortedStageCannotChangeActiveParameters) {
  ActiveModelEndpoint endpoint;endpoint.identity("robot_1_",true,false);
  srv::SetActiveModel::Request r;r.operation="prepare";r.model=model();srv::SetActiveModel::Response out;
  endpoint.handle(r,out);ASSERT_TRUE(out.success)<<out.message;
  r.operation="abort";endpoint.handle(r,out);ASSERT_TRUE(out.success);
  bool applied=false;endpoint.apply_pending([&](const auto&){applied=true;});EXPECT_FALSE(applied);
  r.operation="commit";endpoint.handle(r,out);EXPECT_FALSE(out.success);
}
TEST(ActiveModel, KinematicModelUpdatePreservesStateAndCovariance) {
  casadi::DM x=casadi::DM::ones(18,1),P=casadi::DM::eye(18)*.05;
  handover_vehicle_model(false,false,x,P);
  for(int i=0;i<18;++i){EXPECT_DOUBLE_EQ(double(x(i)),1.);EXPECT_DOUBLE_EQ(double(P(i,i)),.05);}
  handover_vehicle_model(false,true,x,P);
  for(int i=0;i<12;++i){EXPECT_DOUBLE_EQ(double(x(i)),1.);EXPECT_DOUBLE_EQ(double(P(i,i)),.05);}
  for(int i=12;i<18;++i){EXPECT_DOUBLE_EQ(double(x(i)),0.);EXPECT_DOUBLE_EQ(double(P(i,i)),1.);}
  handover_vehicle_model(true,false,x,P);
  for(int i=12;i<18;++i)EXPECT_DOUBLE_EQ(double(P(i,i)),.001);
}
