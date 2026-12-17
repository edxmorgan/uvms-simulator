.. _ros2_control_RA5BHS_hil_setupdoc:

Hardware-in-the-Loop Setup
==========================

Install and build the workspace first; see :doc:`installation`.

Sensor Mounts
-------------

The vehicle Xacro declares the camera and DVL mounts. The fixed
``<prefix>dvl_joint`` connects ``<prefix>base_link`` to ``<prefix>dvl_link``;
``robot_state_publisher`` publishes this transform for both simulated and real
vehicles. Adjust the DVL origin in the selected vehicle's Xacro when calibrating
its mounting pose. The vehicle drivers do not broadcast a second DVL mount.

Prerequisites
-------------

- BlueOS must be running on ``aarch64``.
- Install the BlueOS ROS 2 extension on the vehicle companion computer.
- Apply the configuration settings from the
  `BlueOS ROS 2 extension thread <https://discuss.bluerobotics.com/t/blueos-ros2-extension-v0-0-2-is-here/19324/5?u=mrrobot_1>`_.

Launch Hardware
---------------

Use the hardware launch arguments only when the corresponding hardware is
connected and configured:

.. code-block:: shell

   ros2 launch ros2_control_blue_reach_5 robot_system_multi_interface.launch.py \
       use_manipulator_hardware:=true \
       use_vehicle_hardware:=true \
       sim_robot_count:=0 \
       task:=interactive

Pass ``serial_port:=/dev/ttyUSB1`` to select a known arm device; the default
``auto`` searches serial-by-ID, USB and ACM devices.

Mixed hardware/simulation launches use the same launch file with one hardware
flag enabled and the other disabled.

Driver transport behavior
-------------------------

The arm transport validates COBS framing, CRC and packet size before dispatch.
Receive/disconnect and transmit failures latch until reconnection; arm command
writes report a hardware error when the transport fails. Reconfiguring the arm
uses one feedback subscription per packet type. The controller hands the newest
joint-command batch to a transport worker. New commands replace queued ones.
The worker discards batches older than 50 ms and defers periodic traffic while
more than 57 bytes await transmission in the host queue. Each packet write
has a 20 ms retry deadline. A host write does not confirm device receipt.

Missing, invalid, or stale feedback on any claimed joint (500 ms freshness
limit) inhibits motion and requests hardware deactivation. The transport worker
sends a broadcast disable while polling and state publication continue. The
controller-manager write cycle does not join these workers. Fresh replies alone
do not rearm the driver. Explicit reactivation requires fresh joint feedback,
a healthy connection, and a completed disable transition. Physical stopping time
under loss of communication requires a separate device-level test.

The DVL transport skips malformed JSON or sensor messages and limits each input
frame to 64 KiB. EOF or an oversized frame stops the connection; an explicit
restart joins the old reader before reconnecting. Automatic reconnection and a
connection deadline are not implemented. Sensor timestamp resets still require
reconfiguration of the vehicle interface. Offline PTY and loopback tests cover
these transport behaviors; they do not establish physical device timing.

BlueROV Thruster Mapping and Sign Check
---------------------------------------

Before closed-loop tests, check thruster numbering and force direction against
this diagram.

.. image:: images/thruster_config_sign.jpg
   :alt: BlueROV thruster numbering and positive force direction convention
   :align: center
   :width: 80%

Use the direct-thruster keyboard task for the in-water check. See
:ref:`direct_thruster_keyboard_task` for the launch command and key mapping.
Test one thruster channel at a time before running any vehicle feedback
controller:

- The keyboard channel drives the physical thruster with the same number as
  the diagram.
- Positive and negative commands produce thrust in the expected forward/reverse
  directions.

If a keyboard channel drives the wrong physical thruster, fix the BlueROV
thruster output mapping before running feedback control. If a thruster spins in
the wrong forward/reverse direction, use the thruster ``direction`` parameter in
``description/ros2_control/vehicle_system_multi_interface.ros2_control.xacro``.
Set it to ``1`` or ``-1`` to match the diagram.

State estimator selection
-------------------------

One launch option selects estimation for every vehicle and arm component,
including physical hardware and every simulated robot:
``state_estimator:=kinematic_kalman`` (the default) or
``state_estimator:=disturbance_ekf`` (uses the validated shared active model;
never used during calibration). In simulation, a missing validated active model
starts kinematic Kalman until calibration and menu Apply are complete. Model
versions can be applied and the simulated estimator switched through the menu;
manual report-path launch arguments are not required.
The disturbance mode is unsupported when ``use_manipulator_hardware:=true``:
startup rejects that combination because native manipulator disturbance feedback
has not been validated. Use the default kinematic mode for any physical arm.
The obsolete ``vehicle_state_estimator`` option is rejected; it is not an alias.

The default vehicle estimator restores the constant-acceleration filter from
``931eebb`` and ``9295269``:
18 states for pose, body velocity and body acceleration, with the original
initial covariance and discrete process/measurement noise. Missing or repeated
measurements are excluded from correction, including invalid dry DVL readings.
Current sensor-frame and mount-offset conversions remain in effect.

Vehicle tracking distinguishes the latest DVL ping from the last accepted
velocity observation. Invalid pings are not measurements of zero velocity and
cannot overwrite a pending valid velocity/covariance or refresh its receipt
clock. Each accepted observation is fused once. Navigation may predict through
a brief rejected ping within the existing ``dvl_timeout_s`` budget (0.5 seconds
by default). If no valid observation has been received, or its age exceeds that
budget, vehicle tracking is stopped and requires a new explicit execution action
after feedback recovers. IMU, pressure and numerical-estimator validity remain
independent requirements. Disturbance and identification qualification additionally
require the latest full sensor set; bounded navigation prediction does not qualify
a disturbance estimate. Navigation fault messages name the unavailable inputs.

The default arm estimator uses the per-joint kinematic Kalman filters. The
default mode does not produce disturbance estimates; acceleration states are
never published as wrench estimates. Select ``state_estimator:=disturbance_ekf``
to enable the dynamics/disturbance estimators for configurations without a
physical arm.

Arm disturbance EKF
-------------------

Simulated arms support the disturbance estimator. Physical arms reject this
selection rather than presenting an unvalidated shadow observer as available
disturbance feedback. Native support requires calibrated current-to-torque
conversion and independent validation with known loads before it can be enabled.

Architecture & HIL Presentation
-------------------------------

Arm augmented disturbance EKF (shadow commissioning)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The Reach hardware driver now runs the same generated 12-state coupled arm
disturbance EKF as simulation (e, d, c, b; the gripper is excluded). It exports
the same 112 arm GPIO fields, including disturbance means, variances, validity,
and nominal model parameters. The nominal model is shared in
``nominal_arm_parameters.hpp``; existing controller-facing state filters and
actuator commands are unchanged during commissioning.

This is **estimation-only**, not validated physical disturbance compensation.
``estimator_disturbance_observable.*`` remains zero on hardware to prevent the
DR controller from admitting this posterior. In the demo layout the zero status
therefore also means "hardware shadow mode", not necessarily physical contact.
Use ``estimator_valid`` to decide whether a displayed estimate is current.
No simulator injection or contact-truth topic is used by this hardware observer.

The observer uses measured motor current converted by the existing calibrated
current-to-torque map, never commanded effort. Each position/velocity/current
field of all four joints must advance before an update. Receive-time skew is
limited to 50 ms, age to 150 ms, and prediction intervals to 100 ms. These are
host receive timestamps, not synchronized device acquisition timestamps.
The interval input is the endpoint average of measured torque. A dropout or
invalid numerical result invalidates and re-seeds the observer. Repeated reads
of the same serial feedback do not reduce its covariance.

Within 0.01 rad of an existing Xacro joint bound, the estimate is marked invalid:
the real mechanical stop reaction is unknown. No new joint limits are defined.
After release the filter re-seeds. An interior stall, gearbox friction or an
external constraint cannot be uniquely identified as external load from these
signals alone. The nominal gravity assumes the current fixed model orientation;
base motion, payload and calibration mismatch can appear in the disturbance.

Commissioning procedure:

1. Rebuild and restart the hardware launch; verify the startup SHADOW warning.
2. Subscribe PlotJuggler to ``/dynamic_joint_states`` and regenerate bindings for
   that launch. Simulator injection curves are not measured hardware truth.
3. With the arm supported and clear of stops, verify position/current signs,
   units, sample timing, and ``estimator_valid`` before interpreting torque.
4. Record unloaded and independently measured known-load trials in both signs.
   Calibrate the current map, nominal friction/payload and measurement noise.
5. Keep compensation disabled until physical tests establish accuracy and safe
   controller admission. Software tests do not establish hardware readiness.

For a detailed walkthrough of the hardware architecture and HIL test setup,
consult the slide deck:

`Architecture & HIL Presentation <https://lsumail2-my.sharepoint.com/:p:/g/personal/emorg31_lsu_edu/EZNXdx-t7KlGj5Qo0V1qlxQBU7RX0Y2PIy5yE-KyVJcoLg?e=94xglK>`_

Controller-facing arm feedback freshness
----------------------------------------

The physical arm's kinematic filter predicts on each hardware read. Position and
velocity corrections each require a new serial receipt timestamp; repeated reads
of the same packet do not provide new evidence. The hardware uses
``ekf_update_fresh`` from ``libmEKF_next.so``, generated alongside the synchronous
filter in ``Floating-KinDyn-Graph/usage/joint_ekf.ipynb``. Build and restart the
hardware process together when updating this export and its caller.

This corrects a repeated-measurement defect that reproduced oscillation in the
former non-unified controller during a nominal multirate test. It does not
change controller gains or the control law,
enable shadow-observer compensation, or relax missing-feedback faults. The current controller adapters are described in simlab's
``docs/oges_settling.rst``. Physical performance requires a fresh recording
after restart.

Arm current-derived effort
--------------------------

For the four physical arm joints, ``effort`` is the estimated motor torque
``measured_current / kt``. Here the configured ``kt`` has units of current per
joint torque. This estimate includes nonzero motor effort at rest; it does not
subtract the configured static-friction current. Friction and external load are
not measured by the current sensor and cannot be inferred as a deadband.
Identification and the shadow observer receive this same motor-effort estimate.
Its accuracy still depends on torque/current calibration; it is not a torque
sensor measurement. Mechanical-power estimates using this field inherit that
limitation and do not represent electrical consumption.

``computed_effort`` remains the requested controller effort. The existing
hardware command map can add a static-current offset, so requested effort and
current-derived motor effort need not match. This telemetry correction does not
change that command map, controller gains, current limits or gripper behavior.
The idealized moving-branch net-torque conversion remains used by the simulated
actuator, where its friction loss is an explicit model assumption.

Controller timing and simulation faults
------------------------------------------

Feedback controllers use elapsed time between their own callbacks, not the
arm's published ``sim_period`` (which may be zero at reset). Timer and interval
use steady time normally and ROS time with ``use_sim_time=true``, matching the
controller manager clock policy. The first callback establishes the origin;
backward/zero intervals or gaps over the existing 0.5 second feedback freshness
budget fault execution instead of silently integrating a discontinuity. This
is an admission bound, not a claim of stability for arbitrary sample intervals.
Timing continues while idle/paused, so Execute does not integrate idle time.
Vehicle, arm, hold and reference replay share this interval. PID arm validates
it before mutating its integral; the unified Namor adapters validate the same
supplied interval. Recorded kinematics includes ``controller_interval_sec`` separately
from plant telemetry.

On control exceptions (including arm hold), feedback loss or command-controller
loss, commands are stopped and simulated components are requested to pause.
``pause_sim_vehicle`` and ``pause_sim_manipulator`` hold commands and freeze
physics without resetting plant state. A completed observation is consumed
exactly once even if pause arrives between write and read; a new write cannot
overwrite it. The vehicle stores the completed step's duration separately from
pause-updated telemetry, as the arm already does.

Simulation capabilities come from the launch configuration, independently of
the interactive gate. Physical components never receive simulation requests.
Ungated Robot execution stays held after a fault until explicit reset/release.
The interactive gate waits for pause acknowledgements and requires an explicit
execution action to resume. A failed pause leaves execution blocked and logs
the failure; it cannot guarantee physics has stopped if the service is absent.

Release requests have a two-second steady-time response deadline. Partial
failure and Stop during release trigger compensating pauses. Transaction tokens
prevent old acknowledgements from authorizing a newer execution or clearing a
newer pause/reset barrier. Late release replies trigger another pause because
cancelling a local future cannot revoke server execution. These independent ROS
services are not an atomic multi-component release: transient movement before
compensation remains possible under delayed communication. Normal Stop after a
completed release still stops commands without freezing physics.

Validation covers the standard native simulator with the interactive backend,
gated/ungated and mixed-component fault dispatch, and native
write/pause/read/release orderings. No physical motion was used. Native active
plant steps reject nonpositive periods before integration. A paused component
can retain/reset telemetry without advancing physics.

The audited Python timing/transition functions have 304/304 executable
statements and 116/116 branch exits covered, without exclusions. The exact
scope, source hashes and raw coverage are recorded in
``diagnostics/execution_transition_audit``; this is not whole-repository or
physical-system coverage.

The batch/RL backend has a separate explicit-step contract. CPU and CUDA GPU
validation covers invalid timestep rejection without mutation, positive steps,
held physics with logical-time advancement, release through actions, reset,
malformed state/action rejection, and serialized concurrent Python steps.
GPU mutation validation precedes state changes, and synchronous GPU steps retain
the Python GIL through device completion. External CUDA pointer users must
synchronize their own accesses. The ROS batch wrapper converts invalid periods
and integration exceptions into hardware ERROR instead of unwinding the manager.
It does not provide interactive per-component pause services.

Real /clock timer tests cover 0.5x, 1x, 2x and 5x, paused clocks, backward jumps
and excessive forward jumps. A full native ROS-time launch also completed first
Execute, clock pause and resume at those rates. However, the accelerated test
did not sustain the nominal 150 Hz controller rate at 2x/5x (199/50 command pairs
per approximately two ROS seconds). These are functional timing tests, not
accelerated tracking-performance certification; gaps below the 0.5 second
freshness budget do not themselves prove adequate control bandwidth.

Sensor transform ownership
--------------------------

Camera articulation is exported as ``camera_mount_joint/position``. The normal
and physical-scene robot state publishers use that joint with the selected
vehicle's URDF mount and optical frame; vehicle drivers publish only the base
pose. Both robot state publishers take their publication frequency from the
shared controller update rate. Hardware camera angle remains inferred from PWM,
not measured feedback.

The existing ``mocap_link`` denotes an external measurement reference, not a
robot-mounted marker. The launch owns its static map alignment through
``mocap_origin`` (x y z roll pitch yaw), preserving the previous default
``-0.170 0 0.200 0 0 0``. Calibrate this for the deployment. It is deliberately
not attached to the moving robot body.
