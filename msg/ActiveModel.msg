# Authoritative controller/observer model. This never sets simulated plant dynamics.
string robot_prefix
uint64 revision
string sha256
string state_estimator
bool vehicle_calibrated
bool arm_calibrated
bool gripper_calibrated
bool vehicle_hardware
bool arm_hardware
bool vehicle_submerged_only
float64[33] vehicle_parameters
float64[81] arm_parameters
float64[3] gripper_parameters
