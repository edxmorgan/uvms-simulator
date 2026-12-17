# Simulation-only, one leased injection stream per robot. Body axes use the
# same convention as the vehicle dynamics; torque is about the body origin.
std_msgs/Header header
string session_id
uint64 sequence
# Acquisition must contain only zeros. Release invalidates this session.
bool acquire
bool release
# Generator's physical waveform coordinate, distinct from ROS header time.
# Acquisition/release commands have waveform_sample=false.
bool waveform_sample false
float64 waveform_time -1.0
geometry_msgs/Wrench body_wrench
string[4] joint_names
float64[4] joint_torques
