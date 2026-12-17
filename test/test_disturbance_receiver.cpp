#include <gtest/gtest.h>
#include <limits>
#include <thread>
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "ros2_control_blue_reach_5/disturbance_receiver.hpp"
using namespace ros2_control_blue_reach_5;

TEST(DisturbanceReceiver, SignedAndAbsoluteMechanicalPower) {
  msg::DisturbanceCommand m;
  m.body_wrench.force.x=2.; m.body_wrench.force.y=-3.; m.body_wrench.torque.z=.5;
  m.joint_torques={.1,-.2,.3,-.4};
  const auto vehicle=DisturbanceReceiver::mechanical_power(m,true,{1.,1.,0.,0.,0.,2.},{});
  EXPECT_DOUBLE_EQ(vehicle.first,0.); // signed cancellation is physically meaningful
  EXPECT_DOUBLE_EQ(vehicle.second,6.); // absolute work must not cancel axes
  const auto arm=DisturbanceReceiver::mechanical_power(m,false,{}, {1.,1.,1.,1.});
  EXPECT_NEAR(arm.first,-.2,1e-12);
  EXPECT_DOUBLE_EQ(arm.second,1.);
}

TEST(DisturbanceReceiver, PausedAcknowledgementAndCompletedWorkAreDistinct) {
  auto context=std::make_shared<rclcpp::Context>();
  context->init(0,nullptr);
  rclcpp::NodeOptions options; options.context(context);
  auto node=std::make_shared<rclcpp::Node>("disturbance_receiver_contract",options);
  rclcpp::ExecutorOptions executor_options; executor_options.context=context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(node);
  DisturbanceReceiver receiver(node,"test_sync_","vehicle");
  receiver.paused(true);
  msg::DisturbanceState observed;
  auto subscription=node->create_subscription<msg::DisturbanceState>(
      "/test_sync_/disturbance/vehicle/state",rclcpp::QoS(1).reliable(),
      [&](msg::DisturbanceState::ConstSharedPtr state){observed=*state;});
  auto publisher=node->create_publisher<msg::DisturbanceCommand>(
      "/test_sync_/disturbance/command",rclcpp::QoS(1).reliable());
  const auto wait=[&](const auto &predicate) {
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!predicate() && std::chrono::steady_clock::now()<deadline) {
      executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return predicate();
  };
  ASSERT_TRUE(wait([&]{return publisher->get_subscription_count()>0;}));
  msg::DisturbanceCommand command;
  command.header.frame_id="test_sync_base_link";
  command.joint_names={"test_sync__axis_e","test_sync__axis_d","test_sync__axis_c","test_sync__axis_b"};
  command.session_id="synchronized-execution"; command.sequence=1; command.acquire=true;
  publisher->publish(command);
  ASSERT_TRUE(wait([&]{return observed.accepted_sequence==1;}));
  command.acquire=false; command.sequence=2; command.body_wrench.force.x=-2.;
  command.waveform_sample=true; command.waveform_time=0.;
  publisher->publish(command);
  ASSERT_TRUE(wait([&]{return observed.accepted_sequence==2;}));
  EXPECT_TRUE(observed.paused);
  EXPECT_EQ(observed.accepted_session,command.session_id);
  EXPECT_EQ(observed.applied_sequence,0u);
  EXPECT_EQ(observed.step,0u);
  EXPECT_DOUBLE_EQ(observed.dynamics_time,0.);
  receiver.paused(false);
  receiver.completed(receiver.sample(),.005,{}, {1.,0.,0.,0.,0.,0.});
  const auto first_step=receiver.completed_snapshot().first_step;
  EXPECT_TRUE(first_step.valid);
  EXPECT_TRUE(first_step.waveform_sample);
  EXPECT_EQ(first_step.sequence,2u);
  EXPECT_DOUBLE_EQ(first_step.waveform_time,0.);
  EXPECT_DOUBLE_EQ(first_step.dynamics_time-first_step.step_duration,0.);
  ASSERT_TRUE(wait([&]{return observed.applied_sequence==2;}));
  EXPECT_TRUE(observed.applied_waveform_sample);
  EXPECT_DOUBLE_EQ(observed.applied_waveform_time,0.);
  EXPECT_DOUBLE_EQ(observed.injected_power_signed,-2.);
  EXPECT_DOUBLE_EQ(observed.injected_power_abs,2.);
  EXPECT_DOUBLE_EQ(observed.injected_work_signed,-.01);
  EXPECT_DOUBLE_EQ(observed.injected_work_abs,.01);
  receiver.reset();
  ASSERT_TRUE(wait([&]{return observed.generation==1;}));
  EXPECT_FALSE(observed.lease_active);
  EXPECT_EQ(observed.accepted_sequence,0u);
  EXPECT_EQ(observed.applied_sequence,0u);
  EXPECT_FALSE(observed.applied_waveform_sample);
  EXPECT_DOUBLE_EQ(observed.injected_work_abs,0.);
  EXPECT_FALSE(receiver.completed_snapshot().first_step.valid);
  executor.remove_node(node);
  context->shutdown("receiver contract complete");
}

TEST(DisturbanceLease, OwnershipExpiryAndRelease) {
  DisturbanceLease lease("robot_1_");
  auto now=DisturbanceLease::Clock::now();
  msg::DisturbanceCommand a;
  a.header.frame_id="robot_1_base_link"; a.joint_names=lease.names();
  a.session_id="A"; a.sequence=1; a.acquire=true;
  EXPECT_TRUE(lease.receive(a,now));
  EXPECT_EQ(lease.accepted_sequence(now),1u);
  auto b=a; b.session_id="B";
  EXPECT_FALSE(lease.receive(b,now));
  a.acquire=false; a.sequence=2; a.body_wrench.force.x=3.; a.joint_torques[0]=.1;
  EXPECT_TRUE(lease.receive(a,now));
  EXPECT_EQ(lease.accepted_sequence(now),2u);
  EXPECT_FALSE(lease.receive(a,now)); // duplicate cannot renew the lease
  EXPECT_DOUBLE_EQ(lease.sample(now).body_wrench.force.x,3.);
  EXPECT_DOUBLE_EQ(lease.sample(now).joint_torques[0],.1);
  EXPECT_DOUBLE_EQ(lease.sample(now+std::chrono::seconds(1)).body_wrench.force.x,0.);
  EXPECT_EQ(lease.accepted_sequence(now+std::chrono::seconds(1)),0u);
  EXPECT_FALSE(lease.receive(a,now+std::chrono::seconds(2))); // expired session cannot resume
  EXPECT_TRUE(lease.receive(b,now+std::chrono::seconds(2)));
  b.release=true; b.acquire=false; b.sequence=2;
  EXPECT_TRUE(lease.receive(b,now+std::chrono::seconds(2)));
  b.acquire=true; b.release=false; b.sequence=3;
  EXPECT_FALSE(lease.receive(b,now+std::chrono::seconds(2)));
  a.acquire=true; a.body_wrench.force.x=0.; a.joint_torques.fill(0.); a.sequence=10;
  EXPECT_FALSE(lease.receive(a,now+std::chrono::seconds(2))); // older retired owner also stays retired
}
TEST(DisturbanceLease, ValidationAndReset) {
  DisturbanceLease lease("robot_1_");
  auto now=DisturbanceLease::Clock::now();
  msg::DisturbanceCommand a;
  a.header.frame_id="robot_1_base_link"; a.joint_names=lease.names();
  a.session_id="A"; a.sequence=1; a.acquire=true;
  a.body_wrench.force.x=1.; EXPECT_FALSE(lease.receive(a,now));
  a.body_wrench.force.x=0.; a.header.frame_id="world"; EXPECT_FALSE(lease.receive(a,now));
  a.header.frame_id="robot_1_base_link"; a.joint_names[0]="wrong"; EXPECT_FALSE(lease.receive(a,now));
  a.joint_names=lease.names(); EXPECT_TRUE(lease.receive(a,now));
  a.acquire=false; a.sequence=2; a.joint_torques[0]=std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(lease.receive(a,now));
  lease.clear(); EXPECT_FALSE(lease.active(now));
  EXPECT_EQ(lease.accepted_sequence(now),0u);
  EXPECT_DOUBLE_EQ(lease.sample(now).joint_torques[0],0.);
}

TEST(DisturbanceReceiver, CompletedCounterSnapshotIsBoundedChronologicalAndResetScoped) {
  auto context=std::make_shared<rclcpp::Context>();context->init(0,nullptr);
  rclcpp::NodeOptions options;options.context(context);
  auto node=std::make_shared<rclcpp::Node>("completed_counter_ring",options);
  DisturbanceReceiver receiver(node,"test_ring_","vehicle");
  msg::DisturbanceCommand command;command.body_wrench.force.x=-2.;
  for(int step=0;step<300;++step)
    receiver.completed(command,.005,{}, {1.,0.,0.,0.,0.,0.});
  const auto snapshot=receiver.completed_snapshot();
  ASSERT_EQ(snapshot.count,256u);EXPECT_EQ(snapshot.latest_step,300u);
  EXPECT_EQ(snapshot.generation,0u);
  EXPECT_NEAR(snapshot.rows[0][0],.225,1e-12);
  EXPECT_NEAR(snapshot.rows[255][0],1.5,1e-12);
  for(std::size_t i=0;i<snapshot.count;++i) {
    EXPECT_DOUBLE_EQ(snapshot.rows[i][1],.005);
    EXPECT_DOUBLE_EQ(snapshot.rows[i][2],-2.);
    EXPECT_DOUBLE_EQ(snapshot.rows[i][3],2.);
    EXPECT_NEAR(snapshot.rows[i][4],-2.*snapshot.rows[i][0],1e-12);
    EXPECT_NEAR(snapshot.rows[i][5],2.*snapshot.rows[i][0],1e-12);
    if(i) EXPECT_GT(snapshot.rows[i][0],snapshot.rows[i-1][0]);
  }
  receiver.completed(command,.005,{}, {1.,0.,0.,0.,0.,0.});
  EXPECT_NEAR(snapshot.rows[255][0],1.5,1e-12); // A service copy never aliases the live ring.
  receiver.reset();const auto reset=receiver.completed_snapshot();
  EXPECT_EQ(reset.count,0u);EXPECT_EQ(reset.latest_step,0u);EXPECT_EQ(reset.generation,1u);
  rclcpp::ExecutorOptions executor_options;executor_options.context=context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);executor.add_node(node);
  auto client=node->create_client<std_srvs::srv::Trigger>("/test_ring_/disturbance/vehicle/snapshot");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(1)));
  auto response=client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_EQ(executor.spin_until_future_complete(response,std::chrono::seconds(2)),rclcpp::FutureReturnCode::SUCCESS);
  const auto result=response.get();
  ASSERT_TRUE(result->success);
  const auto json=result->message;
  EXPECT_NE(json.find("simlab.disturbance_terminal_snapshot.v1"),std::string::npos);
  EXPECT_NE(json.find("\"component\":\"vehicle\""),std::string::npos);
  EXPECT_NE(json.find("\"generation\":1"),std::string::npos);
  EXPECT_NE(json.find("\"rows\":[]"),std::string::npos);
  executor.remove_node(node);context->shutdown("completed ring test done");
}
