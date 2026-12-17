// Native estimator tests: no simulator process or actuator commands.
#include <gtest/gtest.h>
#include "ros2_control_blue_reach_5/kinematic_vehicle_filter.hpp"
#include "ros2_control_blue_reach_5/nominal_arm_parameters.hpp"
#include "ros2_control_blue_reach_5/sim_reach_system_multi_interface.hpp"

namespace ros2_control_blue_reach_5 {
TEST(DisturbanceMetadata, PreservesPosteriorEpochFullDensityAndReset) {
  DisturbanceStateMetadata<4> metadata;
  casadi::DM Q=casadi::DM::eye(12)*.01;
  Q(8,9)=Q(9,8)=.002;
  metadata.update(1795653743123456789LL,Q,8);
  EXPECT_DOUBLE_EQ(metadata.seconds,1795653743.);
  EXPECT_DOUBLE_EQ(metadata.nanoseconds,123456789.);
  EXPECT_DOUBLE_EQ(metadata.process_covariance[1],.002);
  std::vector<hardware_interface::StateInterface> interfaces;
  metadata.export_interfaces("arm",interfaces);
  EXPECT_EQ(interfaces.size(),20u);
  const auto generation=metadata.generation;
  metadata.reset();
  EXPECT_GT(metadata.generation,generation);
  EXPECT_DOUBLE_EQ(metadata.seconds,-1.);
  EXPECT_TRUE(std::isnan(metadata.process_covariance[0]));
}

struct ArmEstimatorTestAccess {
  static void calibrated_reset() {
    SimReachSystemMultiInterfaceHardware h;
    h.disturbance_estimator_enabled_=true;
    h.info_.joints.resize(5);h.hw_joint_struct_.resize(5);
    auto packed=casadi::DM::vertcat(pack_manipulator_dynamics(default_manipulator_dynamics()));
    h.calibrated_arm_model_.resize(81);
    for(int i=0;i<81;++i)h.calibrated_arm_model_[i]=double(packed(i));
    h.calibrated_arm_model_[0]*=1.03;
    h.calibrated_gripper_model_={320.,380.,20.};
    h.reset_joint_estimators();
    EXPECT_DOUBLE_EQ(double(h.estimator_nominal_parameters_(0)),h.calibrated_arm_model_[0]);
    EXPECT_DOUBLE_EQ(h.estimator_model_readback_[0],h.calibrated_arm_model_[0]);
    h.reset_identified_models();h.apply_identified_models();
    EXPECT_DOUBLE_EQ(double(h.estimator_nominal_parameters_(0)),h.calibrated_arm_model_[0]);
    h.hw_joint_struct_[4].current_state_.position=.006;
    h.seed_joint_estimator_from_state(4,h.hw_joint_struct_[4].current_state_);
    EXPECT_DOUBLE_EQ(h.gripper_observer_.model[0],320.);
    EXPECT_DOUBLE_EQ(h.gripper_observer_.x[0],.006);
    EXPECT_EQ(h.identification_ack_[3],1.);
  }
  static void kinematic_default() {
    using casadi::DM;
    SimReachSystemMultiInterfaceHardware h;
    ASSERT_TRUE(h.select_state_estimator());
    EXPECT_FALSE(h.disturbance_estimator_enabled_);
    h.info_.hardware_parameters["state_estimator"]="invalid";
    EXPECT_FALSE(h.select_state_estimator());
    h.info_.hardware_parameters["state_estimator"]="kinematic_kalman";
    ASSERT_TRUE(h.select_state_estimator());
    h.info_.joints.resize(5);
    h.hw_joint_struct_.resize(5);
    const std::string dir=TEST_CASADI_DIR;
    h.utils_service.manip_Exkalman_update=casadi::external("ekf_update",dir+"/libmEKF_next.so");
    h.utils_service.forward_kinematics=casadi::external("fkeval",dir+"/libFK.so");
    h.utils_service.forward_kinematics_com=casadi::external("fkcomeval",dir+"/libFKcom.so");
    h.reset_joint_estimators();
    std::array<DM,5> expected;
    for(unsigned i=0;i<5;++i) {
      auto &state=h.hw_joint_struct_[i].current_state_;
      state.position=.1*(i+1);state.velocity=.02*(i+1);
      const DM measurement(std::vector<double>{state.position,state.velocity});
      expected[i]=h.utils_service.manip_Exkalman_update(std::vector<DM>{
        h.x_est_list_[i],h.P_est_list_[i],.01,measurement,h.Q_list_[i],h.R_list_[i]})[0];
    }
    h.estimator_completed_dt_=.01;h.sim_step_=1;
    const auto untouched=h.arm_x_est_;
    ASSERT_EQ(h.read(rclcpp::Time(1),rclcpp::Duration::from_seconds(.04)),hardware_interface::return_type::OK);
    EXPECT_TRUE(h.utils_service.manip_disturbance_predict.is_null());
    EXPECT_TRUE(h.utils_service.manip_disturbance_update.is_null());
    EXPECT_DOUBLE_EQ(h.estimator_valid_,0.);
    EXPECT_DOUBLE_EQ(h.disturbance_metadata_.seconds,-1.);
    EXPECT_EQ(double(DM::norm_inf(h.arm_x_est_-untouched)),0.);
    for(unsigned i=0;i<5;++i) {
      const auto &state=h.hw_joint_struct_[i].current_state_;
      EXPECT_NEAR(state.filtered_position,double(expected[i](0)),1e-14);
      EXPECT_NEAR(state.filtered_velocity,double(expected[i](1)),1e-14);
      EXPECT_NEAR(state.estimated_acceleration,double(expected[i](2)),1e-14);
    }
    auto consumed=h.x_est_list_[0];
    ASSERT_EQ(h.read(rclcpp::Time(2),rclcpp::Duration::from_seconds(.04)),hardware_interface::return_type::OK);
    EXPECT_EQ(double(DM::norm_inf(h.x_est_list_[0]-consumed)),0.);
  }
  static void run() {
    using casadi::DM;
    using casadi::Slice;
    SimReachSystemMultiInterfaceHardware h;
    h.info_.hardware_parameters["state_estimator"]="disturbance_ekf";
    ASSERT_TRUE(h.select_state_estimator());
    ASSERT_TRUE(h.disturbance_estimator_enabled_);
    h.is_locked_.assign(5, false);
    h.on_db_.assign(5, .05);
    h.off_db_.assign(5, .10);
    h.arm_torques.assign(5, DM(0.));
    h.update_joint_locks();
    for (int j=0;j<4;++j) EXPECT_TRUE(h.is_locked_[j]);
    h.arm_torques[1]=-.11;
    h.update_joint_locks();
    EXPECT_FALSE(h.is_locked_[1]);
    h.arm_torques[1]=-.07;
    h.update_joint_locks();
    EXPECT_FALSE(h.is_locked_[1]); // original hysteresis is unchanged
    h.arm_joint_locks_enabled_=false;
    h.arm_torques.assign(5, DM(0.));
    h.update_joint_locks();
    for (bool locked:h.is_locked_) EXPECT_FALSE(locked);
    h.is_locked_.assign(5,true);
    h.on_db_.assign(5,100.); // profile edits cannot re-enable startup-disabled locks
    h.update_joint_locks();
    for (bool locked:h.is_locked_) EXPECT_FALSE(locked);
    // Candidate current/torque is freshly computed each write, before gating.
    h.hw_joint_struct_.resize(5);
    h.arm_joint_locks_enabled_=true;
    h.on_db_.assign(5,.05);
    h.off_db_.assign(5,.10);
    h.is_locked_.assign(5,false);
    auto request = [&](double torque) {
      h.arm_torques.assign(5,DM(torque));
      for(auto &joint:h.hw_joint_struct_) {
        joint.current_state_.current=.4;
        joint.current_state_.effort=torque;
        joint.current_state_.computed_effort=torque;
      }
      h.apply_motor_lock();
    };
    request(.04);
    for(int j=0;j<4;++j) {
      EXPECT_TRUE(h.is_locked_[j]);
      EXPECT_EQ(double(h.arm_torques[j]),0.);
      EXPECT_EQ(h.hw_joint_struct_[j].current_state_.current,0.);
      EXPECT_EQ(h.hw_joint_struct_[j].current_state_.effort,0.);
      EXPECT_EQ(h.hw_joint_struct_[j].current_state_.computed_effort,.04);
    }
    EXPECT_EQ(double(h.arm_torques[4]),.04); // gripper not gated
    request(-.07); // locked hysteresis band remains motor-off
    EXPECT_EQ(double(h.arm_torques[0]),0.);
    request(-.11); // unlock from a fresh limited request, not zero feedback
    EXPECT_FALSE(h.is_locked_[0]);
    EXPECT_EQ(double(h.arm_torques[0]),-.11);
    EXPECT_EQ(h.hw_joint_struct_[0].current_state_.current,.4);
    request(-.07);
    EXPECT_FALSE(h.is_locked_[0]);
    EXPECT_EQ(double(h.arm_torques[0]),-.07);
    request(0.); // includes requests removed by the current/position limiter
    EXPECT_TRUE(h.is_locked_[0]);
    h.arm_joint_locks_enabled_=false;
    request(.04);
    EXPECT_FALSE(h.is_locked_[0]);
    EXPECT_EQ(double(h.arm_torques[0]),.04);
    // Receiver ownership/expiry is tested in test_disturbance_receiver.
    h.info_.joints.resize(5);
    h.hw_joint_struct_.resize(5);
    const std::string dir = TEST_CASADI_DIR;
    auto predict = casadi::external("arm_disturbance_ekf_predict",
                                    dir + "/libmDisturbanceEKF_next.so");
    auto plant = casadi::external("Mnext_reg", dir + "/libMnext.so");
    h.utils_service.manip_disturbance_predict = casadi::external(
        "arm_disturbance_ekf_predict_locked", dir + "/libmDisturbanceEKF_next.so");
    h.utils_service.manip_disturbance_update = casadi::external(
        "arm_disturbance_ekf_update_limited", dir + "/libmDisturbanceEKF_next.so");
    h.utils_service.manip_Exkalman_update = casadi::external("ekf_update", dir + "/libmEKF_next.so");
    h.utils_service.forward_kinematics = casadi::external("fkeval", dir + "/libFK.so");
    h.utils_service.forward_kinematics_com = casadi::external("fkcomeval", dir + "/libFKcom.so");
    for (auto &joint:h.hw_joint_struct_) {
      joint.limits_.position_min=-100.;
      joint.limits_.position_max=100.;
    }
    h.reset_joint_estimators();
    for(int i=0;i<4;++i) for(int j=0;j<4;++j)
      EXPECT_DOUBLE_EQ(h.disturbance_covariance_[4*i+j],i==j?1.:0.);
    for (int i = 0; i < 5; ++i) {
      h.hw_joint_struct_[i].current_state_.position = i == 0 ? 3.0 : 1.0;
      h.seed_joint_estimator_from_state(i, h.hw_joint_struct_[i].current_state_);
    }
    const auto nominal = h.estimator_nominal_parameters_;
    const double dt = .01;
    const auto now = rclcpp::Time(1);
    // Caller read period deliberately differs from completed integration dt.
    const auto read_period = rclcpp::Duration::from_seconds(.04);
    EXPECT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
    EXPECT_EQ(h.estimator_valid_, 0.);
    const DM input = DM(std::vector<double>{.2, -.15, .1, -.08});
    const DM initial = h.arm_x_est_;
    const auto prediction = predict(std::vector<DM>{initial, input, nominal, dt});
    auto predict_locked = casadi::external("arm_disturbance_ekf_predict_locked",
                                           dir + "/libmDisturbanceEKF_next.so");
    // Four-stage predictor versus 30-stage plant: discretization bounds below
    // are well below measurement standard deviations (1e-3 rad, sqrt(1e-5) rad/s).
    DM plant_state = DM::zeros(10, 1), plant_input = DM::zeros(5, 1);
    plant_state(Slice(0, 4)) = initial(Slice(0, 4));
    plant_state(Slice(5, 9)) = initial(Slice(4, 8));
    plant_input(Slice(0, 4)) = input;
    const auto stepped = plant(std::vector<DM>{plant_state, plant_input, dt,
        nominal, 300., 400., 0., DM::zeros(4, 1), 200.})[0];
    for (int i = 0; i < 4; ++i) {
      EXPECT_NEAR(double(prediction[0](i)), double(stepped(i)), 1e-7);
      EXPECT_NEAR(double(prediction[0](4+i)), double(stepped(5+i)), 2e-6);
    }
    // Every lock combination must agree with the production constrained plant,
    // including a moving joint being braked by the Baumgarte constraint.
    for (int bits = 0; bits < 16; ++bits) {
      DM mask = DM::zeros(4), moving = initial;
      for (int j = 0; j < 4; ++j) {
        mask(j) = (bits >> j) & 1;
        moving(4+j) = .02 * (j+1);
      }
      DM ps = plant_state;
      ps(Slice(5,9)) = moving(Slice(4,8));
      auto actual = plant(std::vector<DM>{ps, plant_input, dt, nominal,
          300.,400.,0.,mask,200.})[0];
      auto predicted = predict_locked(std::vector<DM>{moving,input,nominal,dt,mask,200.});
      EXPECT_LT(double(DM::norm_inf(predicted[0](Slice(0,4))-actual(Slice(0,4)))), 1e-7);
      EXPECT_LT(double(DM::norm_inf(predicted[0](Slice(4,8))-actual(Slice(5,9)))), 2e-6);
      for (int j = 0; j < 12; ++j) {
        DM plus=moving, minus=moving;
        plus(j)+=1e-6; minus(j)-=1e-6;
        DM numerical=(predict_locked(std::vector<DM>{plus,input,nominal,dt,mask,200.})[0]-
                      predict_locked(std::vector<DM>{minus,input,nominal,dt,mask,200.})[0])/2e-6;
        EXPECT_LT(double(DM::norm_inf(numerical-predicted[1](Slice(),j))),1e-6);
      }
      DM prior = DM::eye(12), noise = DM::eye(12)*.001;
      auto post = h.utils_service.manip_disturbance_update(std::vector<DM>{
          moving,prior,input,nominal,dt,predicted[0](Slice(0,8)),noise,
          DM::eye(8)*1e-5,mask,200.,h.estimator_lower_limits_,h.estimator_upper_limits_,DM::zeros(4)});
      for (int j = 0; j < 4; ++j) if ((bits >> j) & 1) {
        EXPECT_EQ(double(post[0](8+j)), double(moving(8+j)));
        EXPECT_NEAR(double(post[1](8+j,8+j)), 1.001, 1e-10);
      }
    }
    auto limited = casadi::external("arm_disturbance_ekf_predict_limited",
                                    dir + "/libmDisturbanceEKF_next.so");
    // Compare against the production plant followed by its actual clamp rule,
    // for lower and upper impacts at each of the four joints.
    for (int axis=0;axis<4;++axis) for (int sign:{-1,1}) {
      DM moving=initial,lo=DM::ones(4)*-100.,hi=DM::ones(4)*100.;
      moving(4+axis)=sign*1.;
      if(sign<0)lo(axis)=double(initial(axis))-.001;
      else hi(axis)=double(initial(axis))+.001;
      DM ps=plant_state;
      ps(Slice(5,9))=moving(Slice(4,8));
      DM actual=plant(std::vector<DM>{ps,plant_input,dt,nominal,300.,400.,0.,DM::zeros(4),200.})[0];
      for(int j=0;j<4;++j) {
        if(double(actual(j))<double(lo(j))) {
          actual(j)=lo(j);actual(5+j)=std::max(0.,double(actual(5+j)));
        } else if(double(actual(j))>double(hi(j))) {
          actual(j)=hi(j);actual(5+j)=std::min(0.,double(actual(5+j)));
        }
      }
      auto prediction=limited(std::vector<DM>{moving,input,nominal,dt,DM::zeros(4),200.,lo,hi});
      EXPECT_LT(double(DM::norm_inf(prediction[0](Slice(0,4))-actual(Slice(0,4)))),1e-7);
      EXPECT_LT(double(DM::norm_inf(prediction[0](Slice(4,8))-actual(Slice(5,9)))),2e-6);
      for (int j=0;j<12;++j) {
        DM plus=moving,minus=moving;
        plus(j)+=1e-6;minus(j)-=1e-6;
        DM numerical=(limited(std::vector<DM>{plus,input,nominal,dt,DM::zeros(4),200.,lo,hi})[0]-
                      limited(std::vector<DM>{minus,input,nominal,dt,DM::zeros(4),200.,lo,hi})[0])/2e-6;
        EXPECT_LT(double(DM::norm_inf(numerical-prediction[1](Slice(),j))),1e-6);
      }
      DM contact=DM::zeros(4);contact(axis)=1.;
      auto post=h.utils_service.manip_disturbance_update(std::vector<DM>{
          moving,DM::eye(12),input,nominal,dt,prediction[0](Slice(0,8)),
          DM::eye(12)*.001,DM::eye(8)*1e-5,DM::zeros(4),200.,lo,hi,contact});
      EXPECT_EQ(double(DM::norm_inf(post[5])),0.); // contact closes full-vector controller admission
      for(int j=0;j<4;++j) {
        EXPECT_EQ(double(post[0](8+j)),double(moving(8+j)));
        EXPECT_LE(double(post[1](8+j,8+j)),1.001+1e-10);
        EXPECT_GE(double(post[1](8+j,8+j)),0.);
      }
    }
    // Censored contact coordinates are not torque evidence, even when the
    // nominal model predicts no contact. Free-coordinate evidence is retained.
    {
      DM state=initial,P=DM::eye(12),zero=DM::zeros(4),contact=DM::zeros(4);
      contact(2)=1.;
      for(int k=0;k<20;++k) {
        auto prediction=predict(std::vector<DM>{state,input,nominal,dt})[0];
        DM y=prediction(Slice(0,8));y(6)=0.;
        auto post=h.utils_service.manip_disturbance_update(std::vector<DM>{
          state,P,input,nominal,dt,y,DM::eye(12)*.001,DM::eye(8)*1e-5,
          zero,200.,h.estimator_lower_limits_,h.estimator_upper_limits_,contact});
        state=post[0];P=post[1];
        EXPECT_EQ(double(DM::norm_inf(state(Slice(8,12)))),0.);
        EXPECT_EQ(double(DM::norm_inf(post[5])),0.);
      }
      EXPECT_LT(double(DM::trace(P(Slice(8,12),Slice(8,12)))),4.08);
      auto post=h.utils_service.manip_disturbance_update(std::vector<DM>{
          state,P,input,nominal,dt,state(Slice(0,8)),DM::eye(12)*.001,DM::eye(8)*1e-5,
          zero,200.,h.estimator_lower_limits_,h.estimator_upper_limits_,zero});
      EXPECT_EQ(double(DM::norm_inf(post[5]-DM::ones(4))),0.);
    }
    // Regression: the prior predicts an impact but the measured plant has
    // released. A prediction-selected contact mode would permanently disable
    // the disturbance sensitivity needed to explain that release.
    {
      DM state=initial,lo=DM::ones(4)*-100.,hi=DM::ones(4)*100.;
      state(7)=-.2;lo(3)=double(state(3));
      DM free=predict_locked(std::vector<DM>{state,input,nominal,dt,DM::zeros(4),200.})[0];
      ASSERT_LT(double(free(3)),double(lo(3)));
      DM y=free(Slice(0,8));y(3)=double(lo(3))+.002;y(7)=.1;
      auto post=h.utils_service.manip_disturbance_update(std::vector<DM>{
          state,DM::eye(12)*80.,input,nominal,dt,y,
          DM::eye(12)*.001,DM::eye(8)*1e-5,DM::zeros(4),200.,lo,hi,DM::zeros(4)});
      EXPECT_EQ(double(DM::norm_inf(post[5]-DM::ones(4))),0.);
      EXPECT_GT(double(post[0](3)),double(lo(3)));
      EXPECT_GT(std::abs(double(post[0](11))),.001);
      EXPECT_LT(double(post[1](11,11)),80.);
    }
    // Check AD through the nonlinear step, including disturbance columns.
    for (int j = 0; j < 12; ++j) {
      DM plus = initial, minus = initial;
      plus(j) += 1e-6; minus(j) -= 1e-6;
      const DM numerical = (predict(std::vector<DM>{plus,input,nominal,dt})[0] -
                            predict(std::vector<DM>{minus,input,nominal,dt})[0]) / 2e-6;
      EXPECT_LT(double(DM::norm_inf(numerical-prediction[1](Slice(),j))), 1e-6);
    }
    // Applied effort plus a hidden additive load drives truth. Only measured
    // q/dq and applied effort reach read(); the load is not an observer input.
    // Independent original production plant is the observation oracle, not
    // the EKF predictor. Retain the hidden load only in the test's truth state.
    auto advance_truth = [&](DM state, const DM &applied, const DM &parameters, const DM &mask) {
      DM z=DM::zeros(10),u=DM::zeros(5);
      z(Slice(0,4))=state(Slice(0,4)); z(Slice(5,9))=state(Slice(4,8));
      u(Slice(0,4))=applied+state(Slice(8,12));
      auto next=plant(std::vector<DM>{z,u,dt,parameters,300.,400.,0.,mask,200.})[0];
      state(Slice(0,4))=next(Slice(0,4));state(Slice(4,8))=next(Slice(5,9));
      return state;
    };
    const DM load = DM(std::vector<double>{.12, -.09, .06, -.04});
    DM truth = initial;
    truth(Slice(8, 12)) = load;
    for (int step = 1; step <= 400; ++step) {
      const DM applied = input * std::sin(step * dt);
      truth = advance_truth(truth,applied,nominal,DM::zeros(4));
      for (int i = 0; i < 4; ++i) {
        h.hw_joint_struct_[i].current_state_.position = double(truth(i));
        h.hw_joint_struct_[i].current_state_.velocity = double(truth(4+i));
      }
      h.estimator_applied_input_ = applied;
      h.estimator_completed_dt_ = dt;
      h.sim_step_ = step;
      ASSERT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
      EXPECT_EQ(h.estimator_step_, step);
      EXPECT_EQ(h.estimator_valid_, 1.);
      for(int i=0;i<4;++i) for(int j=0;j<4;++j)
        EXPECT_DOUBLE_EQ(h.disturbance_covariance_[4*i+j],double(h.arm_P_est_(8+i,8+j)));
      for (double variance : h.disturbance_variance_) EXPECT_GE(variance, 0.);
    }
    EXPECT_LT(double(DM::norm_inf(h.arm_x_est_(Slice(8,12))-load)), .005);
    // Load changes while locked cannot be inferred from motion. Preserve the
    // previous posterior mean, grow uncertainty, then recover after release.
    const DM held = h.arm_x_est_(Slice(8,12));
    const DM before_lock = h.arm_P_est_;
    truth(Slice(8,12)) = -load;
    for (int step = 401; step <= 700; ++step) {
      const DM mask = step <= 450 ? DM::ones(4) : DM::zeros(4);
      truth = advance_truth(truth,input,nominal,mask);
      for (int i=0; i<4; ++i) {
        h.hw_joint_struct_[i].current_state_.position=double(truth(i));
        h.hw_joint_struct_[i].current_state_.velocity=double(truth(4+i));
      }
      h.estimator_completed_lock_mask_=mask;
      h.estimator_applied_input_=input;
      h.sim_step_=step;
      ASSERT_EQ(h.read(now,read_period),hardware_interface::return_type::OK);
      if (step<=450) {
        EXPECT_LT(double(DM::norm_inf(h.arm_x_est_(Slice(8,12))-held)),1e-12);
        for(int i=0;i<4;++i) {
          EXPECT_EQ(h.estimator_joint_locked_[i],1.);
          EXPECT_NEAR(double(h.arm_P_est_(8+i,8+i)),
              double(before_lock(8+i,8+i))+(step-400)*double(h.arm_Q_(8+i,8+i))*dt,1e-9);
        }
      }
    }
    EXPECT_LT(double(DM::norm_inf(h.arm_x_est_(Slice(8,12))+load)),.005);
    for(double locked:h.estimator_joint_locked_) EXPECT_EQ(locked,0.);
    h.estimator_completed_contact_(2)=1.;
    h.sim_step_+=1;
    ASSERT_EQ(h.read(now,read_period),hardware_interface::return_type::OK);
    EXPECT_EQ(h.estimator_joint_at_limit_[2],1.);
    for(double available:h.estimator_disturbance_observable_)EXPECT_EQ(available,0.);
    EXPECT_EQ(h.estimator_valid_,1.);
    h.estimator_completed_contact_=DM::zeros(4);
    h.sim_step_+=1;
    ASSERT_EQ(h.read(now,read_period),hardware_interface::return_type::OK);
    for(double available:h.estimator_disturbance_observable_)EXPECT_EQ(available,1.);
    // A pause can arrive after a completed plant write but before its read.
    // Exercise both read-during-pause and release-before-the-next-read orderings.
    h.node_frames_interface_ = std::make_shared<rclcpp::Node>("arm_pause_contract_test");
    for (bool read_while_paused : {true, false}) {
      h.sim_step_ += 1.; // completed plant observation, as in the loop above
      const double completed_step = h.sim_step_;
      h.estimator_completed_dt_ = dt;
      h.commands_held_ = h.dynamics_paused_ = true;
      ASSERT_EQ(h.write(now, rclcpp::Duration::from_seconds(.2)), hardware_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(h.sim_step_, completed_step);
      EXPECT_DOUBLE_EQ(h.estimator_completed_dt_, dt);
      if (read_while_paused) {
        ASSERT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
        EXPECT_DOUBLE_EQ(h.estimator_step_, completed_step);
      }
      h.commands_held_ = h.dynamics_paused_ = false;
      if (!read_while_paused) {
        // Releasing between read/write cannot overwrite an unconsumed step.
        ASSERT_EQ(h.write(now, read_period), hardware_interface::return_type::OK);
        EXPECT_DOUBLE_EQ(h.sim_step_, completed_step);
      }
      ASSERT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
      EXPECT_DOUBLE_EQ(h.estimator_step_, completed_step);
      EXPECT_DOUBLE_EQ(h.estimator_valid_, 1.);
    }
    for (double invalid_dt : {0., -.005}) {
      const auto step = h.sim_step_;
      const auto position = h.hw_joint_struct_[0].current_state_.position;
      const auto energy = h.control_energy_;
      EXPECT_EQ(h.write(now, rclcpp::Duration::from_seconds(invalid_dt)),
                hardware_interface::return_type::ERROR);
      EXPECT_EQ(h.sim_step_, step);
      EXPECT_EQ(h.hw_joint_struct_[0].current_state_.position, position);
      EXPECT_EQ(h.control_energy_, energy);
    }
    const DM state = h.arm_x_est_, covariance = h.arm_P_est_;
    EXPECT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
    EXPECT_EQ(double(DM::norm_inf(h.arm_x_est_-state)), 0.);
    EXPECT_EQ(double(DM::norm_inf(h.arm_P_est_-covariance)), 0.);
    h.dynamics_paused_ = true;
    EXPECT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
    EXPECT_EQ(double(DM::norm_inf(h.arm_P_est_-covariance)), 0.);
    h.dynamics_paused_ = false;
    h.sim_step_ += 2;
    EXPECT_EQ(h.read(now, read_period), hardware_interface::return_type::ERROR);
    EXPECT_EQ(h.estimator_valid_, 0.);
    // A plant profile change cannot leak into the nominal observer model.
    h.manipulator_parameters_ = std::vector<DM>(81, DM(99.));
    EXPECT_EQ(double(DM::norm_inf(h.estimator_nominal_parameters_-nominal)), 0.);
    h.reset_joint_simulation_state();
    EXPECT_EQ(h.estimator_valid_, 0.);
    EXPECT_EQ(h.estimator_step_, 0.);
    EXPECT_EQ(h.sim_step_, 0.);
    EXPECT_EQ(h.sim_generation_, 1.);
    for (double value : h.estimated_disturbance_) EXPECT_EQ(value, 0.);
    EXPECT_EQ(double(DM::norm_inf(h.estimator_nominal_parameters_-nominal)), 0.);
    // Pure viscous-friction mismatch is an unknown additive load relative to
    // the fixed nominal model, even when no external torque is injected.
    DM changed_plant = nominal;
    changed_plant(Slice(40,44)) = 1.5 * nominal(Slice(40,44));
    truth = initial;
    for (int i = 0; i < 4; ++i) {
      h.hw_joint_struct_[i].current_state_.position = double(initial(i));
      h.seed_joint_estimator_from_state(i, h.hw_joint_struct_[i].current_state_);
    }
    for (int step = 1; step <= 400; ++step) {
      truth = advance_truth(truth,input,changed_plant,DM::zeros(4));
      for (int i = 0; i < 4; ++i) {
        h.hw_joint_struct_[i].current_state_.position = double(truth(i));
        h.hw_joint_struct_[i].current_state_.velocity = double(truth(4+i));
      }
      h.estimator_applied_input_ = input;
      h.estimator_completed_dt_ = dt;
      h.sim_step_ = step;
      ASSERT_EQ(h.read(now, read_period), hardware_interface::return_type::OK);
    }
    const DM expected_load = -.5 * nominal(Slice(40,44)) * truth(Slice(4,8));
    EXPECT_LT(double(DM::norm_inf(h.arm_x_est_(Slice(8,12))-expected_load)), .005);
    EXPECT_EQ(double(DM::norm_inf(h.estimator_nominal_parameters_-nominal)), 0.);
  }
};
}

TEST(ArmDisturbanceEKF, NativeModelTimingAndReset) {
  rclcpp::init(0, nullptr);
  ros2_control_blue_reach_5::ArmEstimatorTestAccess::run();
  rclcpp::shutdown();
}

TEST(ArmKinematicKalman, DefaultUsesPreviousFilterForAllFiveJointsWithoutAugmentedFunctions) {
  ros2_control_blue_reach_5::ArmEstimatorTestAccess::kinematic_default();
}

#include "ros2_control_blue_reach_5/arm_time_integration.hpp"
#include "ros2_control_blue_reach_5/nominal_arm_parameters.hpp"
TEST(ArmDisturbanceEKF, SchedulingGapUsesSamePlantAndPredictionIntervals) {
  using namespace ros2_control_blue_reach_5;
  using casadi::DM; using casadi::Slice;
  auto plant=casadi::external("arm_plant_next",TEST_CASADI_DIR "/libmDisturbanceEKF_next.so");
  auto predict=casadi::external("arm_disturbance_ekf_predict_locked",TEST_CASADI_DIR "/libmDisturbanceEKF_next.so");
  auto correct=casadi::external("arm_disturbance_ekf_update_limited",TEST_CASADI_DIR "/libmDisturbanceEKF_next.so");
  auto model=DM::vertcat(pack_manipulator_dynamics(default_manipulator_dynamics()));
  for (double duration : {.005,.05,.083,1.11499651,2.}) {
    for(int bits : {0,5,15}) {
      DM mask=DM::zeros(4),x=DM::zeros(12),z=DM::zeros(10);
      for(int j=0;j<4;++j) {mask(j)=(bits>>j)&1; x(j)=j==0?3.1:1.; x(4+j)=.01; z(j)=x(j);z(5+j)=x(4+j);}
      auto truth=arm_time_integration::plant(plant,
        {z,DM::zeros(5),duration,model,300.,400.,0.,mask,200.})[0];
      auto y=DM::vertcat({truth(Slice(0,4)),truth(Slice(5,9))});
      auto out=arm_time_integration::posterior(predict,correct,
        {x,DM::eye(12)*.001,DM::zeros(4),model,duration,y,DM::eye(12)*1e-6*duration,
         DM::eye(8)*1e-5,mask,200.,DM::ones(4)*-100.,DM::ones(4)*100.,DM::zeros(4)});
      for(auto &v:out) for(double d:v.nonzeros()) ASSERT_TRUE(std::isfinite(d));
      EXPECT_LT(double(DM::norm_inf(out[0](Slice(0,8))-y)),1e-6);
      EXPECT_LT(double(DM::norm_inf(out[1]-out[1].T())),1e-12);
      for(int i=0;i<12;++i) EXPECT_GE(double(out[1](i,i)),0.);
      if(bits==15) { EXPECT_LT(double(DM::norm_inf(out[0](Slice(8,12)))),1e-12); }
    }
  }
  EXPECT_THROW(arm_time_integration::intervals(0.,200.),std::runtime_error);
  EXPECT_THROW(arm_time_integration::intervals(6.,200.),std::runtime_error);
  EXPECT_THROW(arm_time_integration::intervals(NAN,200.),std::runtime_error);
  EXPECT_THROW(arm_time_integration::intervals(.01,-1.),std::runtime_error);
}

TEST(ArmDisturbanceEKF, ReducedPlantPreservesOriginalRK4AndGripper) {
  using namespace ros2_control_blue_reach_5;
  using casadi::DM;
  auto original=casadi::external("Mnext_reg",TEST_CASADI_DIR "/libMnext.so");
  auto reduced=casadi::external("arm_plant_next",TEST_CASADI_DIR "/libmDisturbanceEKF_next.so");
  auto model=DM::vertcat(pack_manipulator_dynamics(default_manipulator_dynamics()));
  for(int bits=0;bits<16;++bits) for(double dt:{.005,.01}) {
    DM mask=DM::zeros(4),z=DM::zeros(10);
    for(int j=0;j<4;++j) {mask(j)=(bits>>j)&1;z(j)=.5+.3*j;z(j+5)=.01*(j+1);}
    z(4)=.006;z(9)=.001;
    std::vector<DM> args={z,DM(std::vector<double>{.1,-.05,.07,-.02,.5}),dt,model,300.,400.,2.,mask,200.};
    EXPECT_LT(double(DM::norm_inf(original(args)[0]-reduced(args)[0])),1e-10);
  }
}

TEST(ArmDisturbanceEKF, SubnormalIntegrationPreservesNormalMotionAndArithmeticMode) {
  using namespace ros2_control_blue_reach_5;
  using casadi::DM;
  auto flow=casadi::external("arm_plant_next",TEST_CASADI_DIR "/libmDisturbanceEKF_next.so");
  auto model=DM::vertcat(pack_manipulator_dynamics(default_manipulator_dynamics()));
  for (double velocity : {0.,1e-12,1e-300,1e-310}) {
    for (int bits : {0,5,15}) {
      DM state=DM::zeros(10), mask=DM::zeros(4);
      for (int j=0;j<5;++j) { state(j)=j<4?.5+.3*j:.006; state(j+5)=velocity; }
      for (int j=0;j<4;++j) mask(j)=(bits>>j)&1;
      std::vector<DM> args={state,DM::zeros(5),.005,model,300.,400.,0.,mask,200.};
      auto expected=flow(args)[0];
#if defined(__SSE2__)
      const auto before=_mm_getcsr();
#endif
      auto actual=arm_time_integration::plant(flow,args)[0];
#if defined(__SSE2__)
      EXPECT_EQ(_mm_getcsr(),before);
#endif
      EXPECT_LT(double(DM::norm_inf(actual-expected)),1e-300);
    }
  }
}

#include "ros2_control_blue_reach_5/calibration_admission.hpp"
#include "ros2_control_blue_reach_5/nominal_vehicle_parameters.hpp"
#include <sstream>
TEST(CalibrationAdmission, EKFCannotLoadMissingMalformedOrNonphysicalModel) {
  std::map<std::string,std::string> parameters;
  EXPECT_THROW(uvms::calibration::vehicle(parameters),std::invalid_argument);
  parameters["calibration_validated"]="true";
  parameters["calibrated_vehicle_parameters"]="1 2";
  EXPECT_THROW(uvms::calibration::vehicle(parameters),std::invalid_argument);
  const auto nominal=ros2_control_blue_reach_5::default_nominal_vehicle_parameters();
  std::ostringstream text;
  for(int i=0;i<27;++i)text<<nominal[i]<<' ';
  parameters["calibrated_vehicle_parameters"]=text.str();
  auto model=uvms::calibration::vehicle(parameters);
  EXPECT_EQ(model.size(),33u);
  for(int i=27;i<33;++i)EXPECT_EQ(model[i],0.);
  auto invalid=text.str();invalid.replace(0,invalid.find(' '),"-1");
  parameters["calibrated_vehicle_parameters"]=invalid;
  EXPECT_THROW(uvms::calibration::vehicle(parameters),std::invalid_argument);
}

TEST(CalibrationAdmission, ValidatedArmBaselineSurvivesResetAndIdleIdentifier) {
  ros2_control_blue_reach_5::ArmEstimatorTestAccess::calibrated_reset();
}

TEST(KinematicGyro, DirectRateObservationAvoidsAttitudeDifferentiationLag) {
  using casadi::DM;
  auto update=ros2_control_blue_reach_5::make_kinematic_vehicle_filter();
  auto correct=ros2_control_blue_reach_5::make_kinematic_gyro_correction();
  DM legacy=DM::zeros(18,1), state=legacy;
  DM LP=ros2_control_blue_reach_5::kinematic_vehicle_initial_covariance(),P=LP;
  const auto Q=ros2_control_blue_reach_5::kinematic_vehicle_process_covariance();
  const auto R=ros2_control_blue_reach_5::kinematic_vehicle_measurement_covariance();
  double legacy_error=0,gyro_error=0;int samples=0;
  for(int i=0;i<800;++i) {
    const double t=.005*i,omega=2.*std::acos(-1.)*3.3;
    DM y=DM::zeros(7,1);y(0)=2.;y(2)=.05*std::sin(omega*t);
    DM gyro=DM::zeros(3,1);gyro(1)=.05*omega*std::cos(omega*t);
    auto a=update(std::vector<DM>{legacy,LP,.005,y,Q,R,DM::ones(7,1)});
    legacy=a[0];LP=a[1];
    a=update(std::vector<DM>{state,P,.005,y,Q,R,DM::ones(7,1)});
    auto b=correct(std::vector<DM>{a[0],a[1],gyro,DM::eye(3)*1e-6,DM::ones(3,1)});
    state=b[0];P=b[1];
    if(i>200) {legacy_error+=std::pow(double(legacy(10))-double(gyro(1)),2);
      gyro_error+=std::pow(double(state(10))-double(gyro(1)),2);++samples;}
  }
  EXPECT_LT(std::sqrt(gyro_error/samples),.001);
  EXPECT_LT(gyro_error,legacy_error*.01);
  const auto unchanged=correct(std::vector<DM>{state,P,DM::ones(3,1)*100.,DM::eye(3),DM::zeros(3,1)});
  EXPECT_LT(double(DM::norm_inf(unchanged[0]-state)),1e-14);
  EXPECT_LT(double(DM::norm_inf(unchanged[1]-P)),1e-14);
}
