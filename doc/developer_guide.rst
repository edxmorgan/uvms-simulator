Developer Guide
===============

This page is for extending the stack while preserving the existing state
machine and runtime behavior.

Where Things Live
-----------------

Simulator package:

- ``uvms-simulator/bringup/launch/robot_system_multi_interface.launch.py``:
  main launch file and task selection.
- ``uvms-simulator/msg`` and ``uvms-simulator/srv``: simulator-owned dynamics,
  reset, and camera profile interfaces.
- ``uvms-simulator/hardware``: ros2_control hardware interfaces for real and
  simulated vehicle/manipulator.
- ``uvms-simulator/bringup/config``: launch-time controller-manager
  configuration.
- ``uvms-simulator/description``: xacro/URDF descriptions.
- ``uvms-simulator/hardware/gstreamer_camera_*``: GStreamer camera node and
  driver.
- ``uvms-simulator/bringup/sim_camera_renderer.py``: simulated camera renderer
  with PyVista and Open3D backends.

SimLab package:

- ``uvms-simlab/simlab/interactive_control.py``: RViz menu layout and UI
  callback glue.
- ``uvms-simlab/simlab/uvms_backend.py``: shared backend API used by RViz
  menus and external service clients.
- ``uvms-simlab/msg``, ``uvms-simlab/srv``, and ``uvms-simlab/action``:
  SimLab-owned reference, performance, backend command, and planner action
  interfaces.
- ``uvms-simlab/simlab/robot.py``: robot state machine, controller registry,
  planner/replay dispatch, joystick bridge, grasper handling, logging.
- ``uvms-simlab/simlab/controllers``: controller implementations, including
  ``CmdReplay``.
- ``uvms-simlab/simlab/utils``: shared helper modules. ``geometry.py`` contains
  bounding-volume and marker geometry helpers, ``frames.py`` contains frame and
  pose conversion helpers, ``meshes.py`` contains URDF mesh/FCL/point-cloud
  helpers, and ``interactive_markers.py`` contains RViz interactive-marker helpers.
- ``uvms-simlab/resource/playback_profile``: replay profiles.
- ``uvms-simlab/resource/dynamics_profiles``: whole-robot dynamics parameter
  profiles selected by replay/reset workflows.
- ``uvms-simlab/resource/model_functions``: generated CasADi/shared-library
  model functions grouped by ``arm``, ``vehicle``, and ``whole_body``.
- ``uvms-simlab/simlab/planner_action_server.py`` and
  ``planner_action_client.py``: planner action server/client.

Runtime Modes
-------------

The main runtime modes are:

- ``TELEOP``: joystick/manual command publishing.
- ``PLANNER``: feedback control execution and planner trajectories.
- ``REPLAY``: CSV command replay.
- ``REPLAY_SETTLE``: hardware-only pre-replay controller settling.

Adding a Controller
-------------------

Controller choices are class-based. They live under
``uvms-simlab/simlab/controllers`` and are registered through
``DEFAULT_CONTROLLER_CLASSES``.

To add a controller:

- Create a controller file, for example ``simlab/controllers/my_controller.py``.
- Inherit from ``ControllerTemplate``.
- Implement ``vehicle_controller(...)`` and ``arm_controller(...)``.
- Override ``reset_controller_state()`` if the controller retains integrators,
  previous commands, filters or learned residuals. Independent replay passes
  call this hook before execution; it must preserve configuration and gains.
- For runtime estimated-model configuration, implement ``set_model_profile``
  and declare ``configuration_fields`` or override ``configuration_snapshot``.
  Report effective values, not only a profile label. Unknown plugins reject
  model configuration by default. Do not modify shared parameter classes or
  another robot's model when applying an instance-specific profile.
- Add the class to ``DEFAULT_CONTROLLER_CLASSES`` in
  ``simlab/controllers/__init__.py``.

The control loop calls the currently selected controller with the latest
vehicle/manipulator state and target commands.

Built-in controller behavior is described in :doc:`controls_and_menus`.

Use an existing controller as the signature reference. Vehicle output is a
six-element body-FRD wrench; arm output follows e, d, c, b, a (gripper).
Use estimated feedback and keep model/gain state local to each instance.
Append your class to the existing registry, then rebuild SimLab and restart.

Adding a Planner
----------------

Motion planning lives under ``simlab/motion_planning``. Return a typed
``MotionPlanResult``. The current ``PlanVehicle`` action accepts ``PATH`` only;
the selected trajectory generator adds timing.

Planner choices are class-based. They live under
``uvms-simlab/simlab/motion_planning/planners``. The RViz menu and planner
action server both read from ``DEFAULT_PLANNER_CLASSES``.

To add a planner:

- Create a planner file, for example
  ``simlab/motion_planning/planners/my_planner.py``.
- Inherit from ``PlannerTemplate``.
- Add the class to ``DEFAULT_PLANNER_CLASSES`` in
  ``simlab/motion_planning/planners/__init__.py``.
- Return a ``MotionPlanResult``. Planner plugins should not return raw result
  dictionaries.

Implement ``plan_vehicle`` with the signature in ``PlannerTemplate``, including
``dynamic_obstacle_prediction_speed``. Validate collision clearance before
returning success; use the existing OMPL adapters as examples. Append the class
to the registry rather than replacing built-in entries.

Adding a Trajectory Generator
-----------------------------

Vehicle trajectory generators are class-based plugins under
``uvms-simlab/simlab/motion_planning/trajectory_generators`` and are registered
through ``DEFAULT_VEHICLE_TRAJECTORY_GENERATOR_CLASSES``. The selected generator
turns a planner path into the pose, velocity, and acceleration references
tracked by the active controller.

To add a trajectory generator:

- Create a file, for example
  ``simlab/motion_planning/trajectory_generators/my_generator.py``.
- Inherit from ``VehicleTrajectoryGeneratorTemplate``.
- Implement ``current_reference()``, ``start_from_path(...)``,
  ``update(yaw_blend_factor)`` and ``close()``. Provide read-only timed
  ``preview_samples(...)`` for clearance monitoring.
- Add the class to ``DEFAULT_VEHICLE_TRAJECTORY_GENERATOR_CLASSES`` in
  ``simlab/motion_planning/trajectory_generators/__init__.py``.
- Select it with the ``vehicle_trajectory_generator`` ROS parameter.

Example selection:

.. code-block:: bash

   ros2 run simlab interactive_controller --ros-args \
     -p vehicle_trajectory_generator:=ruckig

The default generator is ``ruckig``.

Adding a Dynamics Backend or Robot Interface
--------------------------------------------

1. Implement the real/sim driver under ``uvms-simulator/hardware``.
2. Define joints, sensors, thrusters and frames under ``description``.
3. Wire hardware selection in ``bringup/launch`` and controllers in
   ``bringup/config``.
4. Expose the shared state/command interfaces, then add SimLab readers only
   where the contract requires them.

Specify frames, units, joint order and signs. Keep sensor conversion, actuator
limits and allocation in the driver. High-level consumers use estimated state;
physical simulation state is reserved for plant integration and evaluation.

Validate interface availability, frame conversions, fresh feedback, zero command
and single-axis allocation before closed-loop operation. Simulation and hardware
should use the same names when they represent the same quantity.

Kinematics and model integration
--------------------------------

``motion_planning/kinematics/forward`` loads FK exports; ``inverse`` registers
whole-body and manipulator solvers. Implement ``WholeBodyIKTemplate`` or
``ManipulatorIKTemplate`` and add the class to ``DEFAULT_IK_CLASSES``.
Use typed requests and return ``IKResult``; failures must not replace targets.

``Robot`` construction selects ``whole_body_ik_name`` and ``manipulator_ik_name``.
Defaults are ``whole_body_endpoint`` and ``manipulator_position``; these are not
launch arguments. Whole-body results are checked against FK and joint bounds.
Arm-only IK solves position with fixed vehicle pose; orientation is unconstrained
and finite output does not guarantee endpoint accuracy.
An IK endpoint is not a collision-checked path.

Generate models in the existing diff_uv and Floating-KinDyn-Graph notebooks.
Consumers load exported ``.casadi``/``.so`` artifacts; do not add source-runtime
imports or parallel export scripts. Use CasADi 3.7.2 for public serialized models
and validate loads/signatures before replacing them. Endpoint IK and its geometric
Jacobian come from ``usage/robot_inverse_kinematics_analysis.ipynb``. Arm EKF
exports come from ``usage/joint_ekf.ipynb``; vehicle exports use diff_uv
``usage/code_generation.ipynb``. Install matching libraries and adapters together.

Custom disturbance waveforms
----------------------------

Add a class in ``simlab/disturbances/my_waveform.py``::

   import math
   from simlab.disturbances.base import DisturbanceWaveform

   class Cosine(DisturbanceWaveform):
       registry_name = "cosine"

       @staticmethod
       def sample(c):
           return math.cos(2 * math.pi * c.frequency * c.elapsed
                           + math.radians(c.phase_deg))

Import it in ``simlab/disturbances/local.py`` and add it to ``LOCAL_WAVEFORMS``.
Rebuild and restart, then use ``--waveform cosine``. Installed packages can
instead register an entry point in the ``simlab.disturbances`` group.

Return a finite dimensionless value; the runtime applies amplitude, delay and
run boundaries. Sampling must be deterministic, fast and nonblocking. Names must
be unique. Optional hooks customize validation, plot style and metadata; see
``DisturbanceWaveform``. Plugins run trusted Python in the node process.

Obstacle sources
----------------

Implement the lifecycle in ``simlab/dynamic_obstacle_sources/behavior.py``:
``initialize``, ``step``, ``on_edit``, ``reset`` and ``close``. Select the source
with ``dynamic_obstacle_source``, ``obstacle_source_config`` and ``obstacle_seed``.
Sources receive scene/observation snapshots and control motion. Frontends own
geometry edits through ``EditDynamicObstacles``. Reset must restore seeded state.

Whole-body trajectory extension
-------------------------------

An opt-in WholeBodyRRTConnect adapter, continuous sampler, sampled nominal
dynamics/collision validation and simulation execution are implemented. The
default joint-space planner and default endpoint task IK remain selected until
the user explicitly selects the whole-body task planner.

The module motion_planning/whole_body.py owns WholeBodyPlanningRequest,
WholeBodyLimits and WholeBodyReference. Requests include a copied model snapshot
in the existing dynamics-profile format, its digest, a state timestamp, a world
frame and a scene revision. Request validation checks shape, finite values,
normalized orientation, limit ordering and start configuration bounds. Source
model adapters remain responsible for model-specific physical checks.

MotionPlanResult.as_whole_body_payload and from_whole_body_payload round trip
timed vehicle and arm arrays, frames, costs, metadata and a backend-owned
continuous trajectory representation. This validates transport structure; the
solver integration must supply independent physical and collision validation.
The representation type identifies the source evaluator that an execution
adapter must reconstruct and validate before admission.

PlannerTemplate.plan_whole_body is an optional capability. Existing vehicle
planners return an explicit unsupported result. The
WholeBodyTrajectorySamplerTemplate contract evaluates one full reference at a
supplied execution time without advancing an internal clock.

The launch-owned ``PlannerActionServer`` prepares static FCL meshes, native
models and solver assets before advertising the explicit ``SolveEndpointIK``,
``PrepareVehicleTrajectory`` and ``PlanWholeBody`` actions at
``planner/endpoint_ik``, ``planner/vehicle_trajectory`` and
``planner/whole_body``. Robot owns request capture and executor admission, not a
private planner process. ``ExecuteMotion`` retains the execution lifecycle.
Static asset readiness is a launch responsibility, not an interactive geometry
preparation menu. Live TF, auxiliary-link transforms, measured state and scene
revision are captured per request and checked again at admission. A scene commit
swaps the engine world through the same held-scene transition protocol.

Opt-in whole-body RRTConnect
~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The adapter in ``simlab/motion_planning/planners/whole_body.py`` plans in SE(3)
plus the four arm coordinates. Source-owned constrained endpoint optimization
jointly chooses vehicle and arm motion under XYZ/joint bounds and a hard upright
cone. The shared source policy minimizes posture first, then rate-normalized
movement within that posture tolerance; there is no fixed-arm first candidate. Feasible holding effort is checked before
admitting an endpoint. A heading-aware direct connection is checked first; native OMPL RRTConnect searches
for a detour when direct edges to the optimized endpoints are blocked. An exact
goal is required; approximate OMPL solutions are rejected.

The installed profile declares a 10-degree operating-posture cone, not a
hardware safety limit, and a 0.01-radian (0.573-degree) tracking margin. Source
IK goals and RRT samples use the inner 9.427-degree cone. A settled measured
start up to 10.573 degrees can enter through a collision-checked and nominally
actuator-feasible return path; it is never projected or replaced by an invented
in-bounds measurement. Return edges cannot exceed their starting tilt (or the
inner-cone bound), and inner-cone knots cannot connect outward. Larger initial
deviations are rejected. Joint, collision and actuator limits remain strict.
This policy reserves reference clearance; it does not certify closed-loop safety.
After a completed whole-body reference, replanning retains that validated final
rest reference while waiting for settling and calculating the next plan.
Interrupted motions retain the existing braking/settling procedure. Measured
arrival and settling remain checked by the existing ExecuteMotion action.
The maximum vehicle tilt is expressed in radians;
yaw is not constrained by that cone. Travel heading is planned separately, as
described below. The constraint is checked analytically over each rotation
geodesic, including its interior extrema. Search uses rate-normalized position
and joint coordinates with native SO(3), sampling rotations inside the declared
upright cone. Translation, arm displacement, base rotation and tilt preferences
are explicit positive ``motion_weights`` (default 4, 1, 4, 1). They express motion
preferences, not measured battery energy. The source builder is
``Floating-KinDyn-Graph/system/whole_body_kinematics.py``; the notebook imports
``build_endpoint_ik_bundle`` and exports one ``endpoint_ik_ipopt.casadi`` artifact.
It contains the two reduced numerical heading variants, exact-pose coordinate
map, and canonical source objectives/constraints. The runtime extracts the needed
variant and solves only four arm coordinates with exact second derivatives.
Vehicle pose follows from ``T_world_tool_goal * inverse(T_vehicle_tool(q))``.
Endpoint IK and whole-body goal selection use the same ``EndpointIK`` driver. Phase one minimizes the fixed posture preference; phase two
minimizes rate-normalized movement while retaining that posture optimum within
``posture_tolerance``. The measured starting configuration stays fixed throughout
both phases. Upright and arm/base alignment are combined posture preferences;
this is not a claim that upright has priority over alignment in incompatible cases.
The alignment setting is passed through both adapters.

``planning_profiles/whole_body.yaml`` is loaded through one shared profile
loader for posture bounds, derivative scales, motion weights and posture
tolerance. Explicit per-request limits can override these defaults. ``endpoint_search_branches`` defaults to four and
``endpoint_search_time_budget`` to 0.2 seconds. Numerical retry seeds vary all
four arm joints, including the elbow. Additional posture/movement solves retain
the incumbent and keep the measured anchor fixed. The budget is checked between
NLP calls; action cancellation and the overall deadline are checked cooperatively
between bounded solver operations. A strictly feasible
current point already within the posture tolerance and with zero movement cost
can be retained without another optimization; broad arrival tolerances cannot
trigger this certificate. If motion refinement fails, the best valid primary
candidate is retained and the diagnostic report identifies that outcome.
Distinct candidates retain IDs and source posture/movement scores. Captured
collision/static-effort rejection can continue the remaining numerical starts
within the same budget; it never silently relaxes the posture cap. Timing
rejection tries the remaining captured endpoints before failing. Diagnostics
identify the candidate actually admitted, separately from the preferred IK point.

The selector reports the best valid candidates found within its time budget.
A near-zero posture cost reaches the primary objective's lower bound within
numerical tolerance; it does not certify globally minimum movement. Movement
refinement remains a local optimization, and positive-posture solutions do not
certify a global posture optimum either. The full-link and actuator checks
remain outside the kinematic NLP. If preferred-posture candidates
cannot yield a feasible path, planning can fail rather than silently accepting
an unsafe or lower-priority endpoint.

``WholeBodyCollisionScene`` clones the existing robot/environment FCL objects;
it never moves live TF-driven collision objects. It checks every available
robot mesh against the environment, plus self-collision between nonadjacent
articulated groups. Fixed groups and adjacent groups at connecting joints are
exempt. Collision geometry retains the existing visual-mesh/triangle-surface
semantics. AABB pruning is conservative. Edge checks sample at most 1 cm of
base translation, 0.025 rad of base rotation and 0.025 rad of arm motion; this
is discrete validation, not a continuous collision certificate.
Continuous leaf rotors use enclosing spheres derived from their source mesh
bounds, covering the entire blade sweep independently of the spinning angle.

``WholeBodyTrajectory`` applies rest-to-rest quintic timing to each original
edge, with shortest-geodesic rotation. It stops at vertices, preserving the
checked geometric path without fitting a different spline. Its exact evaluator
provides world NWU pose, body FRD velocity and its body-coordinate derivative,
plus joint position/velocity/acceleration. Analytical conservative bounds include
the rotating-frame terms in linear acceleration and requested jerk.

Unsaturated inverse-dynamics exports come from Floating-KinDyn's
``usage/export_planning_models.py``. SimLab only supplies parameters and evaluates
them. The vehicle export retains that source model's historical surface support;
the arm uses its uncoupled dynamics. Thruster feasibility uses the current
pseudoinverse allocation and explicitly named physical thruster/arm bounds.
The adapter checks nominal actuator feasibility at intervals no larger than
0.02 seconds, includes vertices, and may increase segment durations. It rejects
infeasible timing instead of clipping effort. These sampled nominal checks do
not establish feasibility under model error or bound effort between samples.
The search considers path and timing together: each directly connected endpoint
gets its initial timing checked before rejected timings are revisited in rounds.
Up to eight uniform timing scales remain available for each path. Static-scene
effort checks use bounded native batches of the same exported equations; moving
scenes retain ordered collision and effort checks. Both use the same continuous
trajectory sampler, sample grid, limits and outer deadline. Diagnostics report
each timing attempt, its duration, sample count and first rejected sample.
No time-optimality, energy-optimality or general sub-second guarantee is claimed.

In RViz, right-click the robot's interactive marker and select:

1. ``Robot Control > Controller > InvDyn`` (or another feedback controller).
2. ``Robot Control > Control Space > task_space``.
3. ``Task Planner > WholeBodyRRTConnect``.
4. Move the end-effector target marker, then select ``Plan & Execute``.

Shared heading and execution ownership
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``motion_planning/heading.py`` owns the travel-heading policy used by joint-space
vehicle trajectories and WholeBodyRRTConnect. The existing per-robot ROS parameter
``vehicle_path_yaw_mode`` defaults to ``path_heading``. A vehicle-only
reference turns to the horizontal travel bearing, translates at that attitude,
and turns to the requested endpoint attitude. WholeBodyRRTConnect ranks
travel heading as a preference alongside coordinated arm motion, timing, and
collision feasibility. Explicit turns hold position and arm joints. Horizontal displacements no larger
than the configured ``task_ik_position_tolerance`` have no resolved travel
bearing; both control spaces retain departure attitude during that transit.
This also covers vertical-only travel and prevents tiny feedback corrections
from requesting large heading changes. The existing position tolerance is the
shared resolution, with no additional heading deadband setting. Corners and
reversals stop before turning.
The alternatives are ``hold`` (departure attitude during transit), ``goal``
(goal attitude during transit), and ``free`` (simultaneous holonomic translation
and rotation). Every mode preserves the exact requested terminal attitude.
Task-axis heading alignment remains a separate endpoint constraint.

For whole-body search, edge validation and reconstructed path expansion use the
same local connection. The expanded path, including turns and coordinated arm
motion, passes the original collision, tilt, derivative and sampled actuator
checks. Joint vehicle trajectories preserve native Ruckig translation
coefficients and include an explicit braking phase for moving starts. Their
continuous XYZ extrema and actual timed braking/turn/transit curve are admitted
against environment bounds and obstacle clearance before execution. Shared
planning-profile angular velocity, acceleration and jerk limits time the turns;
there is no execution-time yaw override that can alter a checked path.
This connection family is conservative and stops at vertices; it is not a claim
of globally optimal or time-optimal travel.

``reference_execution.advance_reference`` is the control loop's single execution
owner for both control spaces. A control tick advances one selected evaluator
and creates one reference. ``ExecutionClock`` uses monotonic elapsed time by
default and the ROS clock when ``use_sim_time`` is explicitly enabled. ROS header
stamps remain separate observation metadata. Preview, display and recording do
not advance execution or sample ahead.

An immutable ``IssuedReference`` captures the state/reference pair before
controller calculation and is committed after actuator publication. It carries
plan identity, execution time, reference stamp, feedback stamp and command stamp.
Vehicle and arm controllers consume that same reference. Metrics, reference
recording, trace and marker observers consume the committed sample with separate
failure status; unavailable metrics are invalidated rather than retaining a stale
arrival result. Controller, gate and actuator-publication failures remain critical.
Whole-body execution retains scene/configuration, feedback, grasper and frame
guards, including while holding the completed reference. Reference completion
does not establish achieved arrival; the action still checks measured errors and
settling.

Reference visualization
~~~~~~~~~~~~~~~~~~~~~~~

The existing RViz planned-waypoints display shows accepted task plans. For
whole-body trajectories, blue is the vehicle path and orange is the tool path
from the same forward kinematics. Spheres mark endpoints. Endpoint IK shows
only the two goal spheres because it returns a setpoint rather than a timed path.
Path geometry is prepared in the launched planner node and remains on the reliable,
transient-local planned-waypoints topic.

``ReferenceMarkerPublisher`` alone owns moving reference markers. Each robot has
its own ``/<robot_prefix>/reference/markers`` MarkerArray topic and RViz display,
with best-effort, volatile, keep-last depth-one QoS on both sides. Each publication
contains the complete vehicle/tool pair at one canonical reference stamp; an
absent layer is explicitly deleted. This prevents historical frames accumulating
and prevents one robot's update from evicting another robot's reference. Startup
cleans up legacy reference IDs once on the durable topic. Visibility transitions
clear the new stream separately from durable paths. ADD markers refresh while
visible and expire after 0.5 seconds if the producer stops.

Green arrows start at the issued reference position and point along linear
reference velocity in both control spaces. The arrowhead is displaced from that
position by the displayed arrow length. A stationary reference is a sphere,
including during a turn in place; attitude and travel direction are distinct.
Tool velocity uses the shared source-exported geometric Jacobian with the same
base twist and arm rates, including angular motion at the tool offset. Marker
publication reuses the committed pose/velocity and never performs a second plan
sample or a display-time extrapolation. These displays do not drive the robot or
target marker. Stopping, resetting or changing control space clears the relevant
reference and task-path layers.

The initial adapter requires stationary obstacles. To clear scripted obstacles
for a first test, enable ``Obstacle marker`` from the robot menu, then right-click
that separate marker and select ``Scene / source > Clear all obstacles > Confirm``.
This leaves static environment geometry intact. Select ``Task Planner > Endpoint IK``
to restore endpoint task planning. ``Path Planner`` continues to select the
existing joint-space vehicle planner independently.

The installed ``planning_profiles/whole_body.yaml`` is the source of default
planning rate/acceleration/jerk and thruster force budgets. Scene XYZ bounds and
arm position/velocity limits come from the live backend; nominal arm effort
budgets come from the existing controller profiles. The selected dynamics
profile supplies the nominal model, with the YAML model name as the startup
fallback. The menu and API use the same backend selection method and report
the selected planner per robot. No diagnostic JSON or terminal configuration
is needed for this workflow.

The API also accepts ``name=WholeBodyRRTConnect`` to select those defaults.
For explicit custom settings, call ``/backend/robot_command`` with
``command=set_task_planner`` and ``name`` containing a JSON object with exactly:

* ``planner``: ``WholeBodyRRTConnect``.
* ``model_profile``: the existing nominal dynamics profile name or absolute path.
* ``limits``: the WholeBodyLimits fields described above. Position bounds are
  world XYZ followed by arm joints. Velocity/acceleration/optional jerk bounds
  are body FRD linear/angular components followed by arm joints. Actuator names
  are ``<prefix>thruster_1`` through ``<prefix>thruster_8``, then the four actual
  arm joint names in exported order. Effort bounds are newtons and newton-metres.
  ``max_vehicle_tilt`` is required, in radians, strictly between zero and pi/2.
  ``vehicle_tilt_tracking_margin`` is optional (zero by default for custom
  configurations); the inner reference cone is maximum minus margin, and
  bounded measured-start recovery admission is maximum plus margin. Both
  the reference cone and admission limit must remain below pi/2.

An optional ``motion_weights`` array overrides the four planning preferences.
The internal request uses ``simlab.whole_body_request.v2`` and captures these
preferences and the attitude bound alongside the nominal model and scene.

The selected configuration is separate from the joint-space planner selection.
The launch-owned planner server prepares static assets before exposing its
planning actions. There is no per-Robot subprocess or manual reselect/readiness
workflow. ``get_state.task_planner_ready`` remains an API availability signal.
Each goal captures current feedback, TF and scene data. Its configured budget
covers request processing, search, timing, validation and admission; static
launch preparation is outside that budget and must be reported separately.
Cancellation and deadline checks are cooperative between bounded native calls.
A canceled or expired request cannot replace the active reference, even if its
native calculation subsequently returns. Cancellation preserves the server's
prepared assets rather than destroying and rebuilding a Robot-owned cache.

Use the existing world task-target API and ``/backend/execute_motion`` with
``command=plan_execute``. Backend captures the measured state and goal, nominal
model, limits, auxiliary-link poses and scene. Admission rechecks feedback,
start pose/joints, configuration and scene before using the execution gate.
The normal control callback then samples vehicle and arm from one reference
clock; existing controllers and reference recording consume those same fields.
Completion waits for the timed reference to finish and measured arrival.
``get_state.whole_body_motion`` exposes duration, completion and validation
metadata. Select ``name=endpoint`` with ``set_task_planner`` to restore endpoint
task IK. Joint-space PlanVehicle planning retains its existing selection.

Isolated kinodynamic benchmark
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

``uvms-simlab/tools/benchmark_whole_body_control.py`` evaluates installed native
OMPL control SST and KPIECE1 without registering or changing a ROS planner.
Export its dynamics from the source owner, then run from the ROS workspace::

   source install/setup.bash
   /usr/bin/python3 /home/mr-robot/sci_ws/Floating-KinDyn-Graph/usage/export_planning_models.py /tmp/whole-body-control-models
   PYTHONPATH="$PWD/src/uvms-simlab:$PYTHONPATH" /usr/bin/python3 src/uvms-simlab/tools/benchmark_whole_body_control.py --models /tmp/whole-body-control-models --output /tmp/whole-body-control-results --seeds 5

The benchmark declares a 10-degree tilt cone, tool-pose and terminal-velocity
tolerances, actuator/velocity/acceleration bounds, sampled jerk checks, and full
robot collision meshes in a simple static floor scene. Geometry and native model
compilation are preparation outside the query budget; endpoint IK, planner setup,
search and validation count inside it. Trials use fresh processes for OMPL seeds.
Only independently validated exact paths within the budget count as successes.

This is an unlocked, uncoupled nominal model, excluding simulator motor-lock
hysteresis, disturbance and electrical limiting. Its effort/time/motion objective
is a declared proxy, not measured electrical energy. Source friction is generally
nonsmooth, so sampled jerk checks do not establish a global jerk certificate.
These experiments do not certify execution through the existing controller and
allocator interfaces, or demonstrate that either planner meets a one-second
whole-body planning requirement.

Initial execution support is all-simulation, a settled start, and stationary
obstacles. On an active plant, Plan & Execute first holds the full measured
vehicle attitude and arm configuration, then waits for 0.4 s of continuously
fresh, low-speed feedback (at most 10 s). The speed limits reserve half the
admission displacement over the one-second planning budget: 0.0025 m/s linear
speed, 0.005 rad/s angular speed and 0.0025 rad/s per arm joint. Vehicle speed
uses a time-weighted average over that horizon. An immediate speed veto and
a bound on the measured vehicle pose excursion prevent that average from
hiding movement. The same checks apply at capture and admission, which
also checks displacement from the captured start against 5 mm, 0.01 rad
vehicle attitude and 0.005 rad per arm joint. The solver budget starts after
settling. A startup-paused plant already at rest can plan without releasing
the hold. The request captures measured
pose and joint positions as a stationary reference boundary; measured
acceleration remains feedback and is not a boundary command. This admits a
bounded initial velocity tracking error, not a moving-start trajectory.
The planner validates the exactly rest-to-rest nominal reference. Coupled dynamics,
moving obstacles, prescribed Cartesian path constraints and hardware execution
are rejected or unsupported. Auxiliary joint poses are frozen for planning;
grasper feedback may differ by at most 1 mm, and grasper commands are rejected
during the timed motion. Other auxiliary joint transforms are checked at
admission and execution; motion beyond 1 mm or 0.01 rad invalidates the snapshot.
Rotor spin is permitted because the swept collision envelope covers all angles.

A planning deadline is a bounded failure, not permission to execute a late
trajectory. Action feedback reports the current planning stage. Checks between
bounded endpoint, collision, timing and actuator-validation operations observe
cancellation and the request deadline. Native calls are not preempted by killing
a private process; their configured caps and the cooperative-check boundaries
limit cancellation responsiveness. Prepared static assets survive goal failure.
The previous reference is retained, and expired results are never replayed.
No finite sampling budget guarantees a solution for every feasible goal.

Further whole-body extensions
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The current task request specifies a goal tool pose. It permits the planner to
choose the intermediate tool route; it does not request continuous tracking of
a Cartesian line, circle or inspection path. Supporting those tasks requires an
explicit route constraint and independent validation of tool-path adherence.

Future planners should reuse the shared request/result contracts, model and
configuration sources, coordinated reference sampler and execution lifecycle
described above. A timed result must define its evaluation between points or
segments. Validation and execution must use that same evaluator; changing its
interpolation requires another validation pass. Dynamic or kinodynamic extensions
must also model coupled loads and actuator allocation explicitly, rather than
infer feasibility from a geometric path or endpoint IK success.

If separate whole-body planning transport is added, preserve the existing
``PlanVehicle`` wire contract and ``ExecuteMotion`` entry point, and transport
the complete coordinated result through the shared conversion and validation
code. ``PlanWholeBody`` currently declares an interface without an advertised
server, as described above.

For benchmark comparisons, prepare one reference and replay it through each
controller. Record the intended tool trajectory as well as the achieved motion
and subsystem references. Any feedback-dependent regeneration is a separately
declared experimental condition.

Run tests
---------

Keep tests that protect control mathematics, actuator bounds, hardware and ROS
interfaces, state transitions, collision safety, recording integrity, or a
reproduced failure. Prefer representative boundary scenarios to full Cartesian
products when the inputs do not interact. Avoid tests for cosmetic constants,
one-line forwarding, source-text absence, and behavior already covered by a
stronger test. Randomized numerical checks complement explicit edge cases and
independent solver comparisons; they do not replace them.

Keep the two repositories below 150 collected Python cases, including
parametrized cases. Build both packages before testing against the generated
ROS interfaces::

   source install/setup.bash
   python3 -m pytest -q src/uvms-simlab/test src/uvms-simulator/test
   colcon test --packages-select ros2_control_blue_reach_5 --ctest-args -L gtest
   colcon test-result --verbose
