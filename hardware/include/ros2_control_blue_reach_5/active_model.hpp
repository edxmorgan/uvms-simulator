#pragma once
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <Eigen/Eigenvalues>
#include <casadi/casadi.hpp>
#include <rclcpp/rclcpp.hpp>
#include "ros2_control_blue_reach_5/msg/active_model.hpp"
#include "ros2_control_blue_reach_5/srv/set_active_model.hpp"
#include "ros2_control_blue_reach_5/identified_arm_model.hpp"

namespace ros2_control_blue_reach_5 {
// Kalman acceleration and EKF disturbance occupy different last-six coordinates.
inline void handover_vehicle_model(bool previous_ekf,bool next_ekf,casadi::DM &x,casadi::DM &P) {
  if(!previous_ekf && !next_ekf)return; // Kinematic estimates do not depend on this model.
  for(int i=12;i<18;++i){x(i)=0.;for(int j=0;j<18;++j){P(i,j)=0.;P(j,i)=0.;}P(i,i)=next_ekf?1.:.001;}
}

// The service stages data; only read() commits observer state/model changes.
// The acknowledgement therefore describes an applied control-boundary revision.
class ActiveModelEndpoint {
 public:
  using Model=msg::ActiveModel;
  using Service=srv::SetActiveModel;
  void identity(std::string prefix,bool arm,bool hardware,bool ekf_supported=true) {
    prefix_=std::move(prefix);arm_=arm;hardware_=hardware;ekf_supported_=ekf_supported;
  }
  void start(const rclcpp::Node::SharedPtr &node,std::string prefix,bool arm,bool hardware,bool ekf_supported=true) {
    identity(std::move(prefix),arm,hardware,ekf_supported);
    service_=node->create_service<Service>("/"+prefix_+(arm_?"set_arm_model":"set_vehicle_model"),
      [this](const Service::Request::SharedPtr request,Service::Response::SharedPtr response){handle(*request,*response);});
  }
  void stop(){service_.reset();}
  static void validate(const Model &m,const std::string &prefix,bool arm,bool hardware,bool ekf_supported=true) {
    if(m.robot_prefix!=prefix || (arm?m.arm_hardware:m.vehicle_hardware)!=hardware ||
       !m.revision || m.revision>=(1ULL<<53) || m.sha256.size()!=64 ||
       !std::all_of(m.sha256.begin(),m.sha256.end(),[](char c){return (c>='0'&&c<='9')||(c>='a'&&c<='f');}))
      throw std::invalid_argument("Active model identity/revision/hash mismatch");
    if(m.state_estimator!="kinematic_kalman" && m.state_estimator!="disturbance_ekf")
      throw std::invalid_argument("Unknown state estimator");
    if(m.state_estimator=="disturbance_ekf" && (!ekf_supported ||
       (arm?!(m.arm_calibrated&&m.gripper_calibrated):!m.vehicle_calibrated)))
      throw std::invalid_argument("EKF requires a validated model and a qualified observer implementation");
    for(const auto &v:{std::vector<double>(m.vehicle_parameters.begin(),m.vehicle_parameters.end()),
                      std::vector<double>(m.arm_parameters.begin(),m.arm_parameters.end()),
                      std::vector<double>(m.gripper_parameters.begin(),m.gripper_parameters.end())})
      for(double x:v)if(!std::isfinite(x))throw std::invalid_argument("Nonfinite active model");
    const auto &p=m.vehicle_parameters;
    Eigen::Matrix<double,6,6> M=Eigen::Matrix<double,6,6>::Zero();
    M.diagonal()<<p[0],p[1],p[2],p[7],p[8],p[9];
    M(0,4)=p[3];M(4,0)=p[6];M(1,3)=p[4];M(3,1)=p[5];
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> eig((M+M.transpose())*.5);
    if((M-M.transpose()).norm()>1e-6 || eig.info()!=Eigen::Success || eig.eigenvalues().minCoeff()<=1e-7 || p[10]<=0 || p[11]<0)
      throw std::invalid_argument("Nonphysical vehicle model");
    for(int i=15;i<27;++i)if(p[i]>1e-7)throw std::invalid_argument("Non-dissipative vehicle drag");
    std::vector<double> theta(48);
    for(int j=0;j<4;++j) {
      theta[12*j]=m.arm_parameters[j];
      for(int k=0;k<3;++k)theta[12*j+1+k]=m.arm_parameters[4+3*j+k];
      for(int k=0;k<6;++k)theta[12*j+4+k]=m.arm_parameters[16+6*j+k];
      theta[12*j+10]=m.arm_parameters[40+j];theta[12*j+11]=m.arm_parameters[44+j];
    }
    if(!uvms::arm_identification::physical(theta,false) ||
       !uvms::arm_identification::physical(std::vector<double>(m.gripper_parameters.begin(),m.gripper_parameters.end()),true))
      throw std::invalid_argument("Nonphysical arm/gripper model");
  }
  void handle(const Service::Request &request,Service::Response &response) {
    std::unique_lock<std::mutex> lock(mutex_);
    response.success=false;
    const auto &m=request.model;
    try {
      if(request.operation=="status") {response.success=true;response.model=current_;return;}
      if(request.operation=="abort") {
        if(stage_ && stage_->revision==m.revision && !applying_) {stage_.reset();commit_=false;}
        response.success=true;response.model=current_;return;
      }
      validate(m,prefix_,arm_,hardware_,ekf_supported_);
      if(current_.revision==m.revision && current_==m) {response.success=true;response.model=current_;return;}
      if(m.revision<=current_.revision)throw std::invalid_argument("Stale active model revision");
      if(request.operation=="prepare") {
        if(commit_||applying_)throw std::invalid_argument("Model commit already in progress");
        stage_=m;response.success=true;response.model=current_;return;
      }
      if(request.operation!="commit" || !stage_ || *stage_!=m)
        throw std::invalid_argument("Commit requires the identical prepared model");
      commit_=true;error_.clear();
      const bool completed=condition_.wait_for(lock,std::chrono::seconds(2),[&]{return current_.revision==m.revision || !error_.empty();});
      if(!completed) {
        if(!applying_){commit_=false;stage_.reset();}
        throw std::runtime_error("Model control-boundary acknowledgement timed out");
      }
      if(!error_.empty())throw std::runtime_error(error_);
      response.success=true;response.model=current_;
    } catch(const std::exception &e){response.message=e.what();response.model=current_;}
  }
  template<class Apply>void apply_pending(Apply apply) {
    Model model;
    {std::lock_guard<std::mutex> lock(mutex_);if(!commit_||!stage_||applying_)return;model=*stage_;applying_=true;}
    std::string error;
    try{apply(model);}catch(const std::exception &e){error=e.what();}
    {std::lock_guard<std::mutex> lock(mutex_);if(error.empty())current_=model;else error_=error;
     stage_.reset();commit_=false;applying_=false;condition_.notify_all();}
  }
 private:
  std::string prefix_,error_;
  bool arm_=false,hardware_=false,ekf_supported_=true,commit_=false,applying_=false;
  std::mutex mutex_;std::condition_variable condition_;
  std::optional<Model> stage_;Model current_;
  rclcpp::Service<Service>::SharedPtr service_;
};
} // namespace ros2_control_blue_reach_5
