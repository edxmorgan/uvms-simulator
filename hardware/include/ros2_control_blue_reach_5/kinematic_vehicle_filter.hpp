// Copyright (C) 2026 Edward Morgan
// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ROS2_CONTROL_BLUE_REACH_5__KINEMATIC_VEHICLE_FILTER_HPP_
#define ROS2_CONTROL_BLUE_REACH_5__KINEMATIC_VEHICLE_FILTER_HPP_

#include <casadi/casadi.hpp>

namespace ros2_control_blue_reach_5 {

inline casadi::DM kinematic_vehicle_initial_covariance()
{
    return casadi::DM::eye(18)*0.001;
}

inline casadi::DM kinematic_vehicle_process_covariance()
{
    casadi::DM diagonal = casadi::DM::zeros(18,1);
    for (int i=0;i<12;++i) diagonal(i)=0.001;
    return casadi::DM::diag(diagonal);
}

inline casadi::DM kinematic_vehicle_measurement_covariance()
{
    casadi::DM diagonal = casadi::DM::ones(7,1)*0.005;
    diagonal(0)=0.01;
    return casadi::DM::diag(diagonal);
}

// The constant-body-acceleration Kalman model used by commit 931eebb.
// Source: diff_uv/usage/uv_ekf.ipynb and diffUV/utils/euler_ops.py.
// State = [NED pose(6), FRD body velocity(6), FRD body acceleration(6)].
// Measurement = [depth, roll, pitch, yaw, body vx, vy, vz], already in
// canonical NED/FRD convention. Unlike the original raw-message ABI, this
// helper does not negate pitch/yaw a second time. Q is discrete covariance
// per update, exactly as in the original model, not a continuous intensity.
// Construct once during initialization: evaluating the SX graph needs no JIT.
inline casadi::Function make_kinematic_vehicle_filter()
{
    using casadi::SX;
    const SX x = SX::sym("x", 18);
    const SX P = SX::sym("P", 18, 18);
    const SX dt = SX::sym("dt");
    const SX y = SX::sym("y", 7);
    const SX Q = SX::sym("Q", 18, 18);
    const SX R = SX::sym("R", 7, 7);
    const SX mask = SX::sym("mask", 7);
    const SX phi = x(3), theta = x(4), psi = x(5);
    const SX cp = cos(phi), sp = sin(phi);
    const SX ct = cos(theta), st = sin(theta);
    const SX cy = cos(psi), sy = sin(psi);
    SX rotation = SX::zeros(3, 3);
    rotation(0,0)=cy*ct; rotation(0,1)=-sy*cp+cy*st*sp; rotation(0,2)=sy*sp+cy*cp*st;
    rotation(1,0)=sy*ct; rotation(1,1)=cy*cp+sp*st*sy; rotation(1,2)=-cy*sp+st*sy*cp;
    rotation(2,0)=-st; rotation(2,1)=ct*sp; rotation(2,2)=ct*cp;
    SX angular = SX::eye(3);
    angular(0,1)=sp*tan(theta); angular(0,2)=cp*tan(theta);
    angular(1,1)=cp; angular(1,2)=-sp;
    angular(2,1)=sp/ct; angular(2,2)=cp/ct;
    const SX J = SX::diagcat({rotation, angular});
    const SX velocity = x(casadi::Slice(6,12));
    const SX acceleration = x(casadi::Slice(12,18));
    const SX pose_rate = SX::mtimes(J, velocity);
    const SX pose_direction = SX::vertcat({pose_rate, SX::zeros(12,1)});
    const SX Jdot = SX::reshape(SX::mtimes(
        SX::jacobian(SX::reshape(J,36,1),x),pose_direction),6,6);
    const SX pose_next = x(casadi::Slice(0,6)) + pose_rate*dt +
        (SX::mtimes(J,acceleration)+SX::mtimes(Jdot,velocity))*(0.5*dt*dt);
    const SX prediction = SX::vertcat({pose_next,velocity+acceleration*dt,acceleration});
    const SX A = SX::jacobian(prediction,x);
    const SX covariance = SX::mtimes(std::vector<SX>{A,P,A.T()})+Q;
    SX H = SX::zeros(7,18);
    for (int i=0;i<7;++i) H(i,2+i)=1;
    const SX M = SX::diag(mask);
    const SX measured_H = SX::mtimes(M,H);
    // Missing rows have zero H and zero innovation. Their independent unit
    // covariance makes S nonsingular without adding a fictitious observation.
    const SX measured_R = SX::mtimes(std::vector<SX>{M,R,M})+
        SX::diag(SX::ones(7,1)-mask);
    const SX expected = SX::mtimes(H,prediction);
    SX innovation = SX::zeros(7,1);
    for (int i=0;i<7;++i)
        innovation(i)=SX::if_else(mask(i)>0,y(i)-expected(i),0);
    const SX S = SX::mtimes(std::vector<SX>{measured_H,covariance,measured_H.T()})+measured_R;
    const SX K = SX::mtimes(std::vector<SX>{covariance,measured_H.T(),SX::inv(S)});
    const SX next = prediction+SX::mtimes(K,innovation);
    const SX next_covariance = SX::mtimes(SX::eye(18)-SX::mtimes(K,measured_H),covariance);
    return casadi::Function("kinematic_vehicle_update",{x,P,dt,y,Q,R,mask},
        {next,next_covariance},{"x","P","dt","y","Q","R","mask"},{"x_next","P_next"});
}

// A direct gyro observation is a linear kinematic measurement, independent of
// vehicle dynamics. Consume each fresh sample once; never differentiate attitude
// to stand in for an available angular-rate measurement.
inline casadi::Function make_kinematic_gyro_correction()
{
    using casadi::SX;
    const SX x=SX::sym("x",18), P=SX::sym("P",18,18);
    const SX gyro=SX::sym("gyro",3), R=SX::sym("R",3,3), mask=SX::sym("mask",3);
    SX H=SX::zeros(3,18);
    for(int i=0;i<3;++i) H(i,9+i)=mask(i);
    const SX M=SX::diag(mask);
    const SX covariance=SX::mtimes(std::vector<SX>{M,R,M})+SX::diag(SX::ones(3,1)-mask);
    const SX expected=SX::mtimes(H,x);
    SX innovation=SX::zeros(3,1);
    for(int i=0;i<3;++i)innovation(i)=SX::if_else(mask(i)>0,gyro(i)-expected(i),0);
    const SX S=SX::mtimes(std::vector<SX>{H,P,H.T()})+covariance;
    const SX K=SX::mtimes(std::vector<SX>{P,H.T(),SX::inv(S)});
    const SX A=SX::eye(18)-SX::mtimes(K,H);
    const SX posterior=SX::mtimes(std::vector<SX>{A,P,A.T()})+
        SX::mtimes(std::vector<SX>{K,covariance,K.T()});
    return casadi::Function("kinematic_gyro_correct",{x,P,gyro,R,mask},
        {x+SX::mtimes(K,innovation),posterior});
}

} // namespace ros2_control_blue_reach_5
#endif
