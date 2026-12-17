#include "ros2_control_blue_reach_5/reach_system_multi_Interface.hpp"
#include <gtest/gtest.h>
#include <pty.h>
#include <poll.h>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

namespace ros2_control_blue_reach_5 {
struct ReachLifecycleTestAccess {
  using Hardware = ReachSystemMultiInterfaceHardware;
  static void check_estimator_initialization() {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info.name="arm_estimator_initialization";
    params.hardware_info.type="system";
    params.hardware_info.hardware_parameters={{"prefix","test_"},{"serial_port","/not/opened/by/on_init"},
      {"state_update_frequency","20"},{"state_estimator","disturbance_ekf"}};
    {
      Hardware unsupported;
      EXPECT_EQ(unsupported.on_init(params),hardware_interface::CallbackReturn::ERROR);
      EXPECT_TRUE(unsupported.utils_service.manip_Exkalman_update.is_null());
      EXPECT_TRUE(unsupported.arm_observer_.predict.is_null());
      EXPECT_FALSE(unsupported.driver_started_);
    }
    params.hardware_info.hardware_parameters.erase("state_estimator");
    const std::array<std::string,5> axes{"e","d","c","b","a"};
    for(unsigned i=0;i<5;++i) {
      hardware_interface::ComponentInfo joint;
      joint.name="test__axis_"+axes[i];joint.type="joint";
      joint.parameters={{"device_id",std::to_string(i+1)},{"home","0"},{"max_effort","1"},
        {"has_position_limits","1"},{"min_position","-1"},{"max_position","1"},
        {"max_velocity","1"},{"soft_k_position","1"},{"soft_k_velocity","1"},
        {"soft_min_position","-1"},{"soft_max_position","1"},{"kt","1"},
        {"forward_I_static","0"},{"backward_I_static","0"}};
      joint.command_interfaces.resize(6);joint.state_interfaces.resize(27);
      for(unsigned k=0;k<6;++k)joint.command_interfaces[k].name="command_"+std::to_string(k);
      for(unsigned k=0;k<27;++k)joint.state_interfaces[k].name="state_"+std::to_string(k);
      params.hardware_info.joints.push_back(joint);
    }
    Hardware default_hardware;
    ASSERT_EQ(default_hardware.on_init(params),hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_FALSE(default_hardware.disturbance_estimator_enabled_);
    EXPECT_FALSE(default_hardware.utils_service.manip_Exkalman_update.is_null());
    EXPECT_TRUE(default_hardware.arm_observer_.predict.is_null());
    EXPECT_TRUE(default_hardware.arm_observer_.update.is_null());
    EXPECT_FALSE(default_hardware.arm_observer_worker_);
    EXPECT_FALSE(default_hardware.driver_started_);
  }
  static void check_estimator_selection(Hardware &h,const char *port) {
    ASSERT_TRUE(h.select_state_estimator());
    EXPECT_FALSE(h.disturbance_estimator_enabled_);
    h.info_.hardware_parameters["state_estimator"]="invalid";
    EXPECT_FALSE(h.select_state_estimator());
    h.info_.hardware_parameters["state_estimator"]="kinematic_kalman";
    ASSERT_TRUE(h.select_state_estimator());
    h.driver_.start(port,1,false);h.driver_started_=true;
    ASSERT_EQ(h.on_activate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_FALSE(h.arm_observer_worker_);
    EXPECT_TRUE(h.arm_observer_.predict.is_null());
    EXPECT_TRUE(h.arm_observer_.update.is_null());
    EXPECT_DOUBLE_EQ(h.arm_observer_.valid,0.);
    h.info_.hardware_parameters["state_estimator"]="disturbance_ekf";
    EXPECT_FALSE(h.select_state_estimator());
    EXPECT_FALSE(h.disturbance_estimator_enabled_);
    EXPECT_FALSE(h.arm_observer_worker_);
    EXPECT_DOUBLE_EQ(h.arm_observer_.valid,0.);
  }
  static void start(Hardware &h, const char *port) {
    h.driver_.start(port,1,false);
    h.driver_started_=true;
    h.hw_joint_struct_.resize(5);
    h.claimed_modes_.assign(5,"effort");
    h.control_level_.assign(5,Hardware::mode_level_t::MODE_EFFORT);
    h.feedback_clocks_.resize(5);
    for(auto &joint:h.hw_joint_struct_) {
      joint.command_state_.effort=2.;
      joint.command_state_.current=1.;
      joint.command_state_.velocity=.5;
    }
    for(auto &clock:h.feedback_clocks_)
      for(unsigned field=0;field<3;++field)
        clock.update(field,JointFeedbackClock::Clock::now());
    h.command_fault_=true;
    h.running_=true;
    h.state_request_worker_=std::thread([&h] {h.pollState(20);});
  }
  static void check_stale_feedback_inhibits_motion(Hardware &h) {
    h.command_fault_ = false;
    // Reproduce a selective reply outage: devices 1/2 stale, others fresh.
    {
      const std::lock_guard<std::mutex> lock(h.access_async_states_);
      for(unsigned joint=0; joint<2; ++joint)
        for(unsigned field=0; field<3; ++field)
          h.feedback_clocks_[joint].update(field,
            JointFeedbackClock::Clock::now()-std::chrono::seconds(1));
    }
    // Exercise the real write callback without sending movement commands.
    h.serial_budget_.command_due(SerialBudget::Clock::now());
    EXPECT_EQ(h.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.005)),
      hardware_interface::return_type::DEACTIVATE);
    EXPECT_TRUE(h.command_fault_);
    EXPECT_TRUE(h.inhibit_motion_);
    const auto started = JointFeedbackClock::Clock::now();
    EXPECT_EQ(h.on_deactivate(rclcpp_lifecycle::State()),
              hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_LT(JointFeedbackClock::Clock::now() - started, std::chrono::milliseconds(5));
    EXPECT_TRUE(h.running_.load());
    EXPECT_TRUE(h.driver_started_);
    EXPECT_EQ(h.on_activate(rclcpp_lifecycle::State()),
              hardware_interface::CallbackReturn::FAILURE);
    for (auto &clock : h.feedback_clocks_)
      for (unsigned field=0; field<3; ++field)
        clock.update(field, JointFeedbackClock::Clock::now());
    EXPECT_EQ(h.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.005)),
      hardware_interface::return_type::DEACTIVATE);
  }
  static void check_stalled_control(Hardware &h, const char *port, int slave) {
    h.driver_.start(port,1,false);
    h.driver_started_ = true;
    h.running_ = true;
    h.hw_joint_struct_.resize(5);
    h.control_level_.assign(5, Hardware::mode_level_t::MODE_VELOCITY);
    h.claimed_modes_.assign(5, "velocity");
    h.feedback_clocks_.resize(5);
    for (auto &clock : h.feedback_clocks_)
      for (unsigned field=0; field<3; ++field)
        clock.update(field, JointFeedbackClock::Clock::now());
    ASSERT_NE(fcntl(slave,F_SETFL,O_NONBLOCK),-1);
    char bytes[1024]{};
    while (::write(slave,bytes,sizeof(bytes)) > 0) {}
    while (::write(slave,bytes,1) > 0) {}
    ASSERT_EQ(errno,EAGAIN);
    h.state_request_worker_=std::thread([&h] { h.pollState(20); });
    for (unsigned tick=1; tick<=2; ++tick) {
      h.serial_budget_.reset();
      for (auto &joint : h.hw_joint_struct_) joint.command_state_.velocity = tick;
      const auto started = SerialBudget::Clock::now();
      EXPECT_EQ(h.write(rclcpp::Time(0),rclcpp::Duration::from_seconds(.005)),
                hardware_interface::return_type::OK);
      EXPECT_LT(SerialBudget::Clock::now()-started,std::chrono::milliseconds(5));
    }
    h.running_ = false;
    h.state_request_worker_.join();
    EXPECT_TRUE(h.driver_.write_failed() || h.pending_output_.has_value());
  }
  static void check_output_order(Hardware &hardware, const char *port, int master) {
    using namespace alpha::driver;
    hardware.driver_.start(port, 1, false);
    hardware.driver_started_ = true;
    hardware.running_ = true;
    Hardware::OutputBatch batch{};
    const auto device = DeviceId::kRotateBase;
    batch[0] = {Hardware::mode_level_t::MODE_VELOCITY, device, 1.0};
    hardware.submit_output(batch);
    batch[0].value = 2.0;
    hardware.submit_output(batch);
    hardware.send_pending_output();
    batch[0].value = 3.0;
    hardware.submit_output(batch);
    ASSERT_EQ(hardware.on_deactivate(rclcpp_lifecycle::State()),
              hardware_interface::CallbackReturn::SUCCESS);
    hardware.send_requested_disable();
    hardware.send_pending_output();

    unsigned velocities = 0;
    bool disabled = false;
    std::vector<unsigned char> frame;
    pollfd descriptor{master, POLLIN, 0};
    while (::poll(&descriptor, 1, 30) > 0) {
      unsigned char byte;
      ASSERT_EQ(::read(master, &byte, 1), 1);
      frame.push_back(byte);
      if (byte != 0) continue;
      const auto packet = Packet::decode(frame);
      frame.clear();
      if (packet.getPacketId() == PacketId::PacketID_VELOCITY) {
        EXPECT_FALSE(disabled);
        EXPECT_EQ(packet.getDeviceId(), device);
        float velocity;
        const auto data = packet.getData();
        ASSERT_EQ(data.size(), sizeof(velocity));
        std::memcpy(&velocity, data.data(), sizeof(velocity));
        EXPECT_FLOAT_EQ(velocity, 2.0f);
        ++velocities;
      }
      if (packet.getPacketId() == PacketId::PacketID_MODE &&
          packet.getDeviceId() == DeviceId::kAllJoints &&
          packet.getData() == std::vector<unsigned char>{static_cast<unsigned char>(Mode::MODE_DISABLE)})
        disabled = true;
    }
    EXPECT_TRUE(disabled);
    EXPECT_EQ(velocities, 1u);
  }
  static void check_switch_dispatch(Hardware &h, const char *port, int master, int slave) {
    using namespace alpha::driver;
    h.driver_.start(port, 1, false);
    h.driver_started_ = true;
    h.running_ = true;
    h.hw_joint_struct_.resize(5);
    h.joint_names_ = {"j0", "j1", "j2", "j3", "j4"};
    h.claimed_modes_.assign(5, "effort");
    h.control_level_.assign(5, Hardware::mode_level_t::MODE_EFFORT);
    for (unsigned i=0; i<5; ++i) h.hw_joint_struct_[i].device_id=i+1;

    Hardware::OutputBatch old_output{};
    old_output[0] = {Hardware::mode_level_t::MODE_CURRENT, DeviceId::kRotateBase, 3.0};
    h.submit_output(old_output);
    // Hold transport dispatch and fill the kernel TX queue. A controller
    // switch must still complete without acquiring dispatch or writing bytes.
    ASSERT_NE(fcntl(slave,F_SETFL,O_NONBLOCK),-1);
    char fill[1024]{};
    while (::write(slave,fill,sizeof(fill)) > 0) {}
    while (::write(slave,fill,1) > 0) {}
    ASSERT_EQ(errno,EAGAIN);
    std::atomic<bool> dispatch_held{false}, release_dispatch{false};
    std::thread transport([&] {
      std::lock_guard<std::mutex> transport(h.dispatch_mutex_);
      dispatch_held.store(true);
      const auto deadline=SerialBudget::Clock::now()+std::chrono::milliseconds(100);
      while(!release_dispatch.load() && SerialBudget::Clock::now()<deadline)
        std::this_thread::yield();
    });
    while(!dispatch_held.load()) std::this_thread::yield();
    const auto started=SerialBudget::Clock::now();
    const auto switched=h.perform_command_mode_switch({"j0/current"},{"j0/effort"});
    const auto duration=SerialBudget::Clock::now()-started;
    release_dispatch.store(true);
    transport.join();
    EXPECT_EQ(switched,hardware_interface::return_type::OK);
    EXPECT_LT(duration,std::chrono::milliseconds(5));
    EXPECT_TRUE(h.mode_transition_pending_);
    EXPECT_FALSE(h.pending_output_);
    // A newer switch must preserve zeroing owed by the first transition.
    EXPECT_EQ(h.perform_command_mode_switch({"j1/current"},{"j1/effort"}),
              hardware_interface::return_type::OK);
    EXPECT_TRUE(h.pending_transition_->changed[0]);
    EXPECT_TRUE(h.pending_transition_->changed[1]);
    h.submit_output(old_output);
    EXPECT_FALSE(h.pending_output_);

    ASSERT_NE(fcntl(master,F_SETFL,O_NONBLOCK),-1);
    while (::read(master,fill,sizeof(fill)) > 0) {}
    h.send_pending_output();
    h.send_pending_transition();
    EXPECT_FALSE(h.mode_transition_pending_);
    Hardware::OutputBatch new_output{};
    new_output[0] = {Hardware::mode_level_t::MODE_CURRENT,DeviceId::kRotateBase,1.0};
    h.submit_output(new_output);
    h.send_pending_output();
    EXPECT_EQ(h.perform_command_mode_switch({"j0/effort"},{"j0/current"}),
              hardware_interface::return_type::OK);
    ASSERT_TRUE(h.mode_transition_pending_);
    ASSERT_EQ(h.on_deactivate(rclcpp_lifecycle::State()),hardware_interface::CallbackReturn::SUCCESS);
    h.send_requested_disable();
    h.send_pending_transition();
    h.submit_output(new_output);
    h.send_pending_output();
    EXPECT_TRUE(h.inhibit_motion_);
    EXPECT_FALSE(h.pending_transition_);
    EXPECT_FALSE(h.pending_output_);

    std::vector<Packet> packets;
    std::vector<unsigned char> frame;
    pollfd descriptor{master,POLLIN,0};
    while (::poll(&descriptor,1,30)>0) {
      unsigned char byte;
      ASSERT_EQ(::read(master,&byte,1),1);
      frame.push_back(byte);
      if(byte!=0)continue;
      packets.push_back(Packet::decode(frame));frame.clear();
    }
    ASSERT_EQ(packets.size(),6u);
    for(unsigned i=0;i<4;++i) {
      EXPECT_EQ(packets[i].getPacketId(), i%2 ? PacketId::PacketID_VELOCITY : PacketId::PacketID_CURRENT);
      EXPECT_EQ(packets[i].getDeviceId(),static_cast<DeviceId>(i/2+1));
      float value;const auto payload=packets[i].getData();
      ASSERT_EQ(payload.size(),sizeof(value));std::memcpy(&value,payload.data(),sizeof(value));
      EXPECT_FLOAT_EQ(value,0.0f);
    }
    EXPECT_EQ(packets[4].getPacketId(),PacketId::PacketID_CURRENT);
    float value;const auto payload=packets[4].getData();
    ASSERT_EQ(payload.size(),sizeof(value));std::memcpy(&value,payload.data(),sizeof(value));
    EXPECT_FLOAT_EQ(value,1.0f);
    EXPECT_EQ(packets.back().getPacketId(),PacketId::PacketID_MODE);
    EXPECT_EQ(packets.back().getDeviceId(),DeviceId::kAllJoints);
    EXPECT_EQ(packets.back().getData(),std::vector<unsigned char>{static_cast<unsigned char>(Mode::MODE_DISABLE)});
  }
  static void check_overdue_poll_fairness(Hardware &h, const char *port, int master) {
    using namespace alpha::driver;
    h.driver_.start(port,1,false);
    h.driver_started_=true;
    h.running_=true;
    ASSERT_NE(fcntl(master,F_SETFL,O_NONBLOCK),-1);
    char drain[1024];
    while(::read(master,drain,sizeof(drain))>0) {}
    Hardware::OutputBatch output{};
    output[0]={Hardware::mode_level_t::MODE_CURRENT,DeviceId::kRotateBase,1.0};
    h.submit_output(output);
    // Make the telemetry interval shorter than a dispatch iteration. This
    // deterministically models admitted transport slots that are all overdue.
    h.state_request_worker_=std::thread([&h] {h.pollState(1000000);});
    unsigned requests=0, commands=0;
    std::vector<unsigned char> frame;
    bool command_follows_one_poll=false;
    const auto deadline=SerialBudget::Clock::now()+std::chrono::milliseconds(200);
    pollfd descriptor{master,POLLIN,0};
    while(commands==0 && SerialBudget::Clock::now()<deadline) {
      if(::poll(&descriptor,1,5)<=0)continue;
      unsigned char byte;
      if(::read(master,&byte,1)!=1)continue;
      frame.push_back(byte);
      if(byte!=0)continue;
      const auto packet=Packet::decode(frame);frame.clear();
      if(packet.getPacketId()==PacketId::PacketID_REQUEST_PACKET)++requests;
      if(packet.getPacketId()==PacketId::PacketID_CURRENT) {
        ++commands;
        command_follows_one_poll=requests==15;
      }
    }
    h.running_=false;
    h.state_request_worker_.join();
    EXPECT_EQ(commands,1u);
    EXPECT_TRUE(command_follows_one_poll) << "Requests before first command: " << requests;
  }
  static void check_stopped(Hardware &h) {
    EXPECT_FALSE(h.running_.load());
    EXPECT_FALSE(h.driver_started_);
    EXPECT_FALSE(h.state_request_worker_.joinable());
    EXPECT_FALSE(h.arm_observer_worker_);
    EXPECT_FALSE(h.spin_thread_.joinable());
    // A latched fault is only cleared by explicit activation.
    EXPECT_TRUE(h.command_fault_);
    for(auto &clock:h.feedback_clocks_)
      EXPECT_FALSE(clock.fresh(JointFeedbackClock::Clock::now()));
    for(auto &mode:h.claimed_modes_) EXPECT_TRUE(mode.empty());
    for(auto &joint:h.hw_joint_struct_) {
      EXPECT_EQ(joint.command_state_.effort,0.);
      EXPECT_EQ(joint.command_state_.current,0.);
      EXPECT_EQ(joint.command_state_.velocity,0.);
    }
    EXPECT_THROW(h.driver_.request(alpha::driver::PacketId::PacketID_POSITION,
      alpha::driver::DeviceId::kRotateBase),std::runtime_error);
  }
};

TEST(ReachLifecycle, FaultAndShutdownStopWorkersAndPermitSerialReconfiguration) {
  int master=-1,slave=-1; char name[256]{};
  ASSERT_EQ(openpty(&master,&slave,name,nullptr,nullptr),0);
  {
    ReachSystemMultiInterfaceHardware hardware;
    ReachLifecycleTestAccess::start(hardware,name);
    ReachLifecycleTestAccess::check_stale_feedback_inhibits_motion(hardware);
    EXPECT_EQ(hardware.on_error(rclcpp_lifecycle::State()),
      hardware_interface::CallbackReturn::SUCCESS);
    ReachLifecycleTestAccess::check_stopped(hardware);
    EXPECT_EQ(hardware.on_cleanup(rclcpp_lifecycle::State()),
      hardware_interface::CallbackReturn::SUCCESS);
    // Reopening the same driver exercises joining and closing, not just flags.
    ReachLifecycleTestAccess::start(hardware,name);
    EXPECT_EQ(hardware.on_shutdown(rclcpp_lifecycle::State()),
      hardware_interface::CallbackReturn::SUCCESS);
    ReachLifecycleTestAccess::check_stopped(hardware);
    EXPECT_EQ(hardware.on_shutdown(rclcpp_lifecycle::State()),
      hardware_interface::CallbackReturn::SUCCESS);
  }
  close(master);close(slave);
}
}


TEST(ReachLifecycle, SaturatedPseudoTerminalDoesNotBlockControlWrite) {
  using namespace ros2_control_blue_reach_5;
  int master=-1, slave=-1; char name[256]{};
  ASSERT_EQ(openpty(&master,&slave,name,nullptr,nullptr),0);
  {
    ReachSystemMultiInterfaceHardware hardware;
    ReachLifecycleTestAccess::check_stalled_control(hardware,name,slave);
  }
  close(master); close(slave);
}

TEST(ReachLifecycle, LatestCommandWinsAndDisableClearsQueuedMotion) {
  using namespace ros2_control_blue_reach_5;
  int master=-1, slave=-1; char name[256]{};
  ASSERT_EQ(openpty(&master, &slave, name, nullptr, nullptr), 0);
  {
    ReachSystemMultiInterfaceHardware hardware;
    ReachLifecycleTestAccess::check_output_order(hardware, name, master);
  }
  close(master);
  close(slave);
}

TEST(ReachLifecycle, SwitchDoesNotWaitForSaturatedTransportAndWorkerZerosBeforeNewCommands) {
  using namespace ros2_control_blue_reach_5;
  int master=-1,slave=-1;char name[256]{};
  ASSERT_EQ(openpty(&master,&slave,name,nullptr,nullptr),0);
  {
    ReachSystemMultiInterfaceHardware hardware;
    ReachLifecycleTestAccess::check_switch_dispatch(hardware,name,master,slave);
  }
  close(master);close(slave);
}

TEST(ReachLifecycle, OverdueTelemetryCannotStarveFreshQueuedCommands) {
  using namespace ros2_control_blue_reach_5;
  int master=-1,slave=-1;char name[256]{};
  ASSERT_EQ(openpty(&master,&slave,name,nullptr,nullptr),0);
  {
    ReachSystemMultiInterfaceHardware hardware;
    ReachLifecycleTestAccess::check_overdue_poll_fairness(hardware,name,master);
  }
  close(master);close(slave);
}

TEST(ReachLifecycle, KinematicDefaultDoesNotStartExperimentalShadowWorker) {
  using namespace ros2_control_blue_reach_5;
  int master=-1,slave=-1;char name[256]{};
  ASSERT_EQ(openpty(&master,&slave,name,nullptr,nullptr),0);
  {
    ReachSystemMultiInterfaceHardware hardware;
    ReachLifecycleTestAccess::check_estimator_selection(hardware,name);
  }
  close(master);close(slave);
}

TEST(ReachLifecycle, DefaultInitializesKinematicFunctionsAndRejectsUnsupportedAugmentedFeedback) {
  ros2_control_blue_reach_5::ReachLifecycleTestAccess::check_estimator_initialization();
}
