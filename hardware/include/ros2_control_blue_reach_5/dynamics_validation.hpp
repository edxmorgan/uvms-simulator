#pragma once

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <string>
#include "ros2_control_blue_reach_5/msg/sim_manipulator_dynamics.hpp"
#include "ros2_control_blue_reach_5/msg/sim_vehicle_dynamics.hpp"

namespace ros2_control_blue_reach_5
{
template<class Range>
inline bool finite_dynamics_values(const Range &values)
{
  return std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);});
}

// Hardware metadata consumes only payload inertia/mass and gravity, not the simulated plant.
inline std::string validate_arm_metadata(const msg::SimManipulatorDynamics &d)
{
  if (!std::isfinite(d.payload_mass) || !finite_dynamics_values(d.payload_inertia) ||
      !finite_dynamics_values(d.gravity_vector) ||
      !std::isfinite(std::hypot(d.gravity_vector[0], d.gravity_vector[1], d.gravity_vector[2])))
    return "payload and gravity values must be finite";
  if (d.payload_mass < 0.0 || std::any_of(d.payload_inertia.begin(), d.payload_inertia.end(),
      [](double value) {return value < 0.0;}))
    return "payload mass and principal inertias must be non-negative";
  return {};
}

inline std::string validate_manipulator_dynamics(const msg::SimManipulatorDynamics &d)
{
  if (const auto error = validate_arm_metadata(d); !error.empty()) return error;
  if (!finite_dynamics_values(d.link_masses) || !finite_dynamics_values(d.link_first_moments) ||
      !finite_dynamics_values(d.link_inertias) || !finite_dynamics_values(d.viscous_friction) ||
      !finite_dynamics_values(d.coulomb_friction) || !finite_dynamics_values(d.static_friction) ||
      !finite_dynamics_values(d.stribeck_velocity) || !finite_dynamics_values(d.payload_com) ||
      !finite_dynamics_values(d.base_pose) || !finite_dynamics_values(d.world_pose) ||
      !finite_dynamics_values(d.tip_offset_pose) ||
      !finite_dynamics_values(std::initializer_list<double>{d.joint_lock_on_deadband,
      d.joint_lock_off_deadband, d.baumgarte_alpha, d.endeffector_mass,
      d.endeffector_damping, d.endeffector_stiffness}))
    return "manipulator dynamics values must be finite";
  for (std::size_t i = 0; i < d.link_masses.size(); ++i) {
    if (d.link_masses[i] <= 0.0) return "link masses must be positive";
    for (std::size_t j = 0; j < 3; ++j)
      if (d.link_inertias[6 * i + j] < 0.0) return "link principal inertias must be non-negative";
    if (d.viscous_friction[i] < 0.0 || d.coulomb_friction[i] < 0.0 ||
        d.static_friction[i] < 0.0 || d.stribeck_velocity[i] < 0.0)
      return "friction magnitudes and Stribeck velocities must be non-negative";
  }
  if (d.joint_lock_on_deadband < 0.0 || d.joint_lock_off_deadband < d.joint_lock_on_deadband)
    return "joint lock deadbands require 0 <= on <= off";
  if (d.baumgarte_alpha < 0.0 || d.endeffector_mass <= 0.0 ||
      d.endeffector_damping < 0.0 || d.endeffector_stiffness < 0.0)
    return "constraint gains must be non-negative and endeffector_mass positive";
  return {};
}

inline std::string validate_vehicle_dynamics(const msg::SimVehicleDynamics &d)
{
  if (!finite_dynamics_values(std::initializer_list<double>{d.m_x_du, d.m_y_dv, d.m_z_dw,
      d.mz_g_x_dq, d.mz_g_y_dp, d.mz_g_k_dv, d.mz_g_m_du, d.i_x_k_dp, d.i_y_m_dq,
      d.i_z_n_dr, d.weight, d.buoyancy, d.x_g_weight_minus_x_b_buoyancy,
      d.y_g_weight_minus_y_b_buoyancy, d.z_g_weight_minus_z_b_buoyancy,
      d.x_u, d.y_v, d.z_w, d.k_p, d.m_q, d.n_r,
      d.x_uu, d.y_vv, d.z_ww, d.k_pp, d.m_qq, d.n_rr}) ||
      !finite_dynamics_values(d.current_velocity) || !finite_dynamics_values(d.thrust_configuration_matrix))
    return "vehicle dynamics values must be finite";
  if (d.m_x_du <= 0.0 || d.m_y_dv <= 0.0 || d.m_z_dw <= 0.0 ||
      d.i_x_k_dp <= 0.0 || d.i_y_m_dq <= 0.0 || d.i_z_n_dr <= 0.0)
    return "vehicle mass and principal inertia coefficients must be positive";
  if (d.weight < 0.0 || d.buoyancy < 0.0) return "weight and buoyancy must be non-negative";
  // diff_uv exports dissipative damping with negative coefficients.
  for (double value : {d.x_u, d.y_v, d.z_w, d.k_p, d.m_q, d.n_r,
      d.x_uu, d.y_vv, d.z_ww, d.k_pp, d.m_qq, d.n_rr})
    if (value > 0.0) return "vehicle damping coefficients must be non-positive";
  if (!std::any_of(d.thrust_configuration_matrix.begin(), d.thrust_configuration_matrix.end(),
      [](double value) {return std::abs(value) > 1.0e-12;}))
    return "thrust_configuration_matrix must contain a nonzero 6x8 row-major matrix";
  return {};
}
}  // namespace ros2_control_blue_reach_5
