#include <gtest/gtest.h>
#include <limits>
#include "ros2_control_blue_reach_5/dynamics_validation.hpp"
#include "ros2_control_blue_reach_5/nominal_arm_parameters.hpp"

using namespace ros2_control_blue_reach_5;

TEST(DynamicsValidation, ArmDefaultsAndSignedGeometryRemainValid)
{
  auto d = default_manipulator_dynamics();
  EXPECT_TRUE(validate_manipulator_dynamics(d).empty());
  d.gravity_vector = {0.0, 0.0, -9.81};
  d.payload_com = {-0.1, 0.2, -0.3};
  EXPECT_TRUE(validate_manipulator_dynamics(d).empty());
}

TEST(DynamicsValidation, RejectsNonfiniteArmValuesAndInvalidPhysicalDomains)
{
  auto d = default_manipulator_dynamics();
  d.world_pose[4] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_manipulator_dynamics(d).empty());
  d = default_manipulator_dynamics();
  d.link_masses[1] = -1.0;
  EXPECT_FALSE(validate_manipulator_dynamics(d).empty());
  d = default_manipulator_dynamics();
  d.joint_lock_off_deadband = d.joint_lock_on_deadband / 2;
  EXPECT_FALSE(validate_manipulator_dynamics(d).empty());
  d = default_manipulator_dynamics();
  d.endeffector_mass = 0.0;
  EXPECT_FALSE(validate_manipulator_dynamics(d).empty());
}

TEST(DynamicsValidation, HardwareMetadataRejectsNonfiniteValuesWithoutRequiringSimulatedPlant)
{
  msg::SimManipulatorDynamics d;
  d.gravity_vector = {0.0, 0.0, 9.81};
  EXPECT_TRUE(validate_arm_metadata(d).empty());
  d.payload_inertia[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validate_arm_metadata(d).empty());
  d.payload_inertia[2] = 0.0;
  d.payload_mass = -1.0;
  EXPECT_FALSE(validate_arm_metadata(d).empty());
  d.payload_mass = 0.0;
  d.gravity_vector[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_arm_metadata(d).empty());
}

TEST(DynamicsValidation, VehicleRejectsNonfiniteAndInvalidCoefficients)
{
  msg::SimVehicleDynamics d;
  d.m_x_du = d.m_y_dv = d.m_z_dw = 1.0;
  d.i_x_k_dp = d.i_y_m_dq = d.i_z_n_dr = 1.0;
  d.thrust_configuration_matrix[0] = 1.0;
  d.x_u = -1.0;
  d.mz_g_x_dq = -0.1;
  EXPECT_TRUE(validate_vehicle_dynamics(d).empty());
  d.current_velocity[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_vehicle_dynamics(d).empty());
  d.current_velocity[0] = 0.0;
  d.thrust_configuration_matrix[2] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validate_vehicle_dynamics(d).empty());
  d.thrust_configuration_matrix.fill(0.0);
  EXPECT_FALSE(validate_vehicle_dynamics(d).empty());
  d.thrust_configuration_matrix[0] = 1.0;
  d.m_x_du = -1.0;
  EXPECT_FALSE(validate_vehicle_dynamics(d).empty());
  d.m_x_du = 1.0;
  d.x_u = 1.0;
  EXPECT_FALSE(validate_vehicle_dynamics(d).empty());
}
