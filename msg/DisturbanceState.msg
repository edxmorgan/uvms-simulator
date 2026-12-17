# Heartbeat plus the load supplied to the last COMPLETED dynamics step.
# A locked joint can have an applied external load without moving.
std_msgs/Header header
string component
string lease_owner
bool lease_active
bool paused
uint64 generation
# Most recent command accepted by this receiver, even while dynamics are paused.
# These fields never imply that a dynamics step has applied the command.
string accepted_session
uint64 accepted_sequence
uint64 step
float64 dynamics_time
float64 step_duration
string applied_session
uint64 applied_sequence
bool applied_waveform_sample false
float64 applied_waveform_time -1.0
# Injection-only mechanical power/work, using the same pre-step velocities as
# the actuator work counters. Signed work distinguishes assistance/dissipation.
float64 injected_power_signed
float64 injected_power_abs
float64 injected_work_signed
float64 injected_work_abs
geometry_msgs/Wrench contact_body_wrench
geometry_msgs/Wrench applied_body_wrench
string[4] joint_names
float64[4] applied_joint_torques
string last_rejection
