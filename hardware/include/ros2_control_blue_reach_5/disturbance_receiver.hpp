#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include "rclcpp/rclcpp.hpp"
#include "ros2_control_blue_reach_5/msg/disturbance_command.hpp"
#include "ros2_control_blue_reach_5/msg/disturbance_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace ros2_control_blue_reach_5 {
// Shared receiver contract for simulated hardware only. No estimator inputs.
class DisturbanceLease {
public:
  using Command = msg::DisturbanceCommand;
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  explicit DisturbanceLease(const std::string &prefix) : frame_(prefix + "base_link") {
    for (size_t i=0; i<4; ++i) names_[i] = prefix + "_axis_" + std::string(1, "edcb"[i]);
  }
  static std::array<double, 6> wrench(const Command &m) {
    return {m.body_wrench.force.x, m.body_wrench.force.y, m.body_wrench.force.z,
            m.body_wrench.torque.x, m.body_wrench.torque.y, m.body_wrench.torque.z};
  }
  bool active(Time now) const { return !owner_.empty() && now-received_ < std::chrono::seconds(1); }
  bool receive(const Command &m, Time now) {
    auto reject = [&](const char *why) { rejection_ = why; return false; };
    if (m.sequence==0 || m.session_id.empty() || m.session_id.size()>128 || m.header.frame_id!=frame_ || m.joint_names!=names_)
      return reject("Invalid session, body frame or joint names");
    bool zero=true;
    for(double v:wrench(m)) { if(!std::isfinite(v)) return reject("Nonfinite wrench"); zero &= v==0.; }
    for(double v:m.joint_torques) { if(!std::isfinite(v)) return reject("Nonfinite torque"); zero &= v==0.; }
    if (m.acquire && (!zero || m.release)) return reject("Acquisition must be zero and not release");
    if (m.waveform_sample && (!std::isfinite(m.waveform_time) || m.acquire || m.release))
      return reject("Invalid waveform sample metadata");
    if (closed_.count(m.session_id)) {
      if(m.release) { rejection_.clear(); return true; } // idempotent release
      return reject("Closed session");
    }
    if (!owner_.empty() && !active(now)) { closed_.insert(owner_); owner_.clear(); }
    if (closed_.count(m.session_id)) return reject("Expired session");
    if (!owner_.empty() && owner_!=m.session_id) return reject("Injection owned by another session");
    if (owner_.empty()) {
      if (!m.acquire) return reject("Acquire before sending loads");
      owner_=m.session_id; sequence_=0;
    }
    if (m.sequence<=sequence_) return reject("Non-increasing sequence");
    sequence_=m.sequence; received_=now; command_=m;
    if(m.release) { closed_.insert(owner_); owner_.clear(); }
    rejection_.clear(); return true;
  }
  Command sample(Time now) const {
    if(active(now)) return command_;
    Command zero; zero.header.frame_id=frame_; zero.joint_names=names_; return zero;
  }
  void clear() { if(!owner_.empty()) closed_.insert(owner_); owner_.clear(); command_=Command{}; }
  std::string owner(Time now) const { return active(now)?owner_:""; }
  uint64_t accepted_sequence(Time now) const { return active(now)?sequence_:0; }
  std::string rejection() const { return rejection_; }
  const std::array<std::string,4> &names() const { return names_; }
private:
  std::string frame_,owner_,rejection_;
  std::unordered_set<std::string> closed_;
  std::array<std::string,4> names_;
  uint64_t sequence_=0;
  Time received_{};
  Command command_;
};

class DisturbanceReceiver {
public:
  using Command = msg::DisturbanceCommand;
  static constexpr std::size_t completed_capacity = 256;
  using CompletedRow = std::array<double,6>;
  struct FirstStep {
    bool valid=false, waveform_sample=false;
    uint64_t sequence=0;
    double dynamics_time=0., step_duration=0., waveform_time=-1.;
  };
  struct CompletedSnapshot {
    uint64_t generation=0, latest_step=0;
    std::size_t count=0;
    std::array<CompletedRow,completed_capacity> rows{};
    FirstStep first_step;
  };
  static std::pair<double,double> mechanical_power(const Command &m, bool vehicle,
      const std::array<double,6> &body_velocity, const std::array<double,4> &joint_velocity) {
    double signed_power=0., absolute_power=0.;
    const auto force=DisturbanceLease::wrench(m);
    for(size_t i=0;i<(vehicle?6u:4u);++i) {
      const double value=vehicle?force[i]*body_velocity[i]:m.joint_torques[i]*joint_velocity[i];
      signed_power+=value; absolute_power+=std::abs(value);
    }
    return {signed_power,absolute_power};
  }
  DisturbanceReceiver(rclcpp::Node::SharedPtr node, const std::string &prefix,
                      const std::string &component) : node_(node), lease_(prefix) {
    state_.component=component; state_.header.frame_id=prefix+"base_link";
    state_.joint_names=lease_.names();
    const auto base="/"+prefix+"/disturbance/";
    sub_=node_->create_subscription<Command>(base+"command",rclcpp::QoS(1).reliable(),
      [this](Command::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_); lease_.receive(*m,DisturbanceLease::Clock::now());
      });
    pub_=node_->create_publisher<msg::DisturbanceState>(base+component+"/state",rclcpp::QoS(1).reliable());
    timer_=node_->create_wall_timer(std::chrono::milliseconds(50),[this] {
      msg::DisturbanceState out;
      { std::lock_guard<std::mutex> lock(mutex_); out=state_;
        const auto now=DisturbanceLease::Clock::now();
        out.lease_owner=lease_.owner(now); out.lease_active=lease_.active(now);
        out.accepted_session=out.lease_owner;
        out.accepted_sequence=lease_.accepted_sequence(now);
        out.last_rejection=lease_.rejection(); }
      out.header.stamp=node_->now(); pub_->publish(out);
    });
    snapshot_service_=node_->create_service<std_srvs::srv::Trigger>(base+component+"/snapshot",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        // Only fixed-size numeric copying takes the dynamics mutex. JSON
        // allocation/formatting is deliberately outside the completed-step path.
        const auto snapshot=completed_snapshot();
        std::ostringstream out;
        out << std::setprecision(17)
            << "{\"schema\":\"simlab.disturbance_terminal_snapshot.v1\",\"component\":"
            << std::quoted(state_.component) << ",\"generation\":" << snapshot.generation
            << ",\"latest_step\":" << snapshot.latest_step
            << ",\"capacity\":" << completed_capacity
            << ",\"columns\":[\"dynamics_time\",\"step_duration\",\"injected_power_signed\","
               "\"injected_power_abs\",\"injected_work_signed\",\"injected_work_abs\"],\"rows\":[";
        for(std::size_t i=0;i<snapshot.count;++i) {
          if(i) out << ',';
          out << '[';
          for(std::size_t j=0;j<snapshot.rows[i].size();++j) {
            const auto value=snapshot.rows[i][j];
            if(!std::isfinite(value)) {
              response->success=false;response->message="Nonfinite completed-step counter";return;
            }
            if(j) out << ',';
            out << value;
          }
          out << ']';
        }
        out << "],\"first_step\":";
        const auto &first=snapshot.first_step;
        if(first.valid) {
          out << "{\"dynamics_time\":" << first.dynamics_time
              << ",\"step_duration\":" << first.step_duration
              << ",\"applied_sequence\":" << first.sequence
              << ",\"applied_waveform_sample\":" << (first.waveform_sample?"true":"false")
              << ",\"applied_waveform_time\":" << first.waveform_time << '}';
        } else out << "null";
        out << '}';
        response->success=true;response->message=out.str();
      });
  }
  CompletedSnapshot completed_snapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    CompletedSnapshot snapshot;
    snapshot.generation=state_.generation;snapshot.latest_step=state_.step;
    snapshot.first_step=first_step_;
    snapshot.count=completed_count_;
    const auto first=(completed_next_+completed_capacity-completed_count_)%completed_capacity;
    for(std::size_t i=0;i<completed_count_;++i)
      snapshot.rows[i]=completed_rows_[(first+i)%completed_capacity];
    return snapshot;
  }
  Command sample() { std::lock_guard<std::mutex> lock(mutex_); return lease_.sample(DisturbanceLease::Clock::now()); }
  void paused(bool paused) { std::lock_guard<std::mutex> lock(mutex_); state_.paused=paused; }
  void completed(const Command &m,double dt, const std::array<double,6> &contact = {},
      const std::array<double,6> &body_velocity = {}, const std::array<double,4> &joint_velocity = {}) {
    std::lock_guard<std::mutex> lock(mutex_);
    state_.dynamics_time+=dt; state_.step_duration=dt; ++state_.step;
    state_.applied_session=m.session_id; state_.applied_sequence=m.sequence;
    state_.applied_waveform_sample=m.waveform_sample; state_.applied_waveform_time=m.waveform_time;
    if(state_.step==1) first_step_={true,m.waveform_sample,m.sequence,state_.dynamics_time,dt,m.waveform_time};
    const auto power=mechanical_power(m,state_.component=="vehicle",body_velocity,joint_velocity);
    state_.injected_power_signed=power.first; state_.injected_power_abs=power.second;
    state_.injected_work_signed+=power.first*dt; state_.injected_work_abs+=power.second*dt;
    completed_rows_[completed_next_]={state_.dynamics_time,dt,power.first,power.second,
        state_.injected_work_signed,state_.injected_work_abs};
    completed_next_=(completed_next_+1)%completed_capacity;
    if(completed_count_<completed_capacity) ++completed_count_;
    if(state_.component=="vehicle") {
      state_.applied_body_wrench=m.body_wrench;
      state_.contact_body_wrench.force.x=contact[0]; state_.contact_body_wrench.force.y=contact[1];
      state_.contact_body_wrench.force.z=contact[2]; state_.contact_body_wrench.torque.x=contact[3];
      state_.contact_body_wrench.torque.y=contact[4]; state_.contact_body_wrench.torque.z=contact[5];
    }
    else state_.applied_joint_torques=m.joint_torques;
  }
  void reset() {
    std::lock_guard<std::mutex> lock(mutex_); lease_.clear();
    ++state_.generation; state_.step=0; state_.dynamics_time=0.; state_.step_duration=0.;
    state_.applied_session.clear(); state_.applied_sequence=0;
    state_.applied_waveform_sample=false; state_.applied_waveform_time=-1.;
    state_.injected_power_signed=0.; state_.injected_power_abs=0.;
    state_.injected_work_signed=0.; state_.injected_work_abs=0.;
    completed_next_=completed_count_=0;
    first_step_=FirstStep{};
    state_.contact_body_wrench=geometry_msgs::msg::Wrench{};
    state_.applied_body_wrench=geometry_msgs::msg::Wrench{}; state_.applied_joint_torques.fill(0.);
  }
private:
  rclcpp::Node::SharedPtr node_;
  DisturbanceLease lease_;
  std::mutex mutex_;
  msg::DisturbanceState state_;
  std::array<CompletedRow,completed_capacity> completed_rows_{};
  FirstStep first_step_;
  std::size_t completed_next_=0, completed_count_=0;
  rclcpp::Subscription<Command>::SharedPtr sub_;
  rclcpp::Publisher<msg::DisturbanceState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr snapshot_service_;
};
}
