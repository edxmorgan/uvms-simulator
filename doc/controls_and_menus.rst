Controls, Menus, and Teleoperation
==================================

The operator-facing launch tasks are:

- ``interactive``: RViz menus, interactive markers, planning, replay,
  waypoint execution, grasper commands, and optional manual joystick command
  input.
- ``manual``: PS4 joystick direct command teleoperation.
- ``direct_thrusters``: keyboard PWM testing for individual thruster channels.

Interactive Task
----------------

The ``interactive`` task starts ``interactive_controller`` and exposes an RViz
interactive-marker menu.

Launch:

.. code-block:: shell

   ros2 launch ros2_control_blue_reach_5 robot_system_multi_interface.launch.py task:=interactive

Select the active robot once from ``Robots``. Tool menus such as ``Path
Planner``, ``Cmd Replay``, ``Grasper``, ``Waypoints``, and ``Plan & Execute``
then operate on that selected robot.

Main menu groups:

- ``Plan & Execute``: activate the currently selected feedback controller if it
  is inactive, then plan and execute the selected target or waypoint mission.
- ``Robots``: select active robot when multiple simulated robots exist.
- ``Waypoints``: add, delete, clear, or stop vehicle waypoint missions.
- ``Path Planner``: select the active robot's planner backend, currently
  ``Bitstar``, ``RRTstar``, or ``RRTConnect``.
- ``Environment``: load a simulation scene.
- ``Obstacle marker``: show the obstacle editor in RViz.
- ``Cmd Replay``: select the active robot's replay profile, reset/play, and
  stop replay. See :doc:`replay_and_experiments` for profile format and
  experiment logging.
- ``Dynamics Profile``: apply a named robot dynamics parameter profile during
  simulation.
- ``Data Recording``: start or stop MCAP recording for the configured robot,
  reference, performance, camera, and dynamic obstacle topics.
- ``Grasper``: open/close the active robot's grasper through feedback
  controllers only.
- ``Reset Manager``: simulator state reset and release controls. Reset clears
  the selected robot's waypoint/path state and the global dynamic obstacle set.
  Requests for hardware namespaces are rejected with a log message.
- ``Robot Control``: select controller, control space, and IK settings for the
  active robot.

Whole-Body Planning
~~~~~~~~~~~~~~~~~~~

1. Select a simulated robot from ``Robots``.
2. Choose a feedback controller such as ``PID`` or ``InvDyn`` from
   ``Robot Control > Controller``.
3. Select ``Robot Control > Control Space > task_space``, then
   ``Task Planner > WholeBodyRRTConnect``.
4. Move the end-effector target marker to the desired pose.
5. To adjust inverse kinematics for the next plan, open
   ``Robot Control > IK Settings``. Select ``x-axis align``, ``y-axis align``, or
   ``z-axis align`` to choose the tool alignment axis. Enable
   ``Align heading`` to use that task axis for vehicle heading alignment.
   Enable ``align arm with base`` to favor arm alignment with the vehicle base.
6. Select ``Plan & Execute`` from the target marker menu. Use
   ``Stop Execution`` to stop the movement.

Scenes and Obstacles
~~~~~~~~~~~~~~~~~~~~

1. Select a scene from ``Environment``. Wait for it to be checked in the menu.
2. Select ``Obstacle marker`` to show the obstacle preview.
3. Right-click the preview and select
   ``Select obstacle > New obstacle (preview)``.
4. Choose the shape and size from ``Obstacle settings (preview)``, then drag
   the marker into position and select ``Add obstacle``.
5. To edit it, pick its name from ``Select obstacle``, make your changes, and
   choose ``Update selected obstacle``.

Feedback Control and Replay
---------------------------

Feedback control and replay are separate operating modes:

- ``PID`` and ``InvDyn`` are closed-loop feedback controllers.
- ``CmdReplay`` is the CSV replay controller. A profile decides whether each
  subsystem replays commands, tracks references, holds its initial state, or
  publishes zero commands.
- ``Plan & Execute`` belongs to feedback-controller operation.
- Replay playback is started from ``Cmd Replay`` after selecting ``CmdReplay``
  and a replay profile.
- Grasper commands belong to feedback-controller operation.

At startup the default PID controller is selected but inactive. It does not
publish closed-loop commands until the user explicitly activates a behavior.
Pressing ``Plan & Execute`` activates the selected feedback controller on
demand.

Controller notes:

- ``PID`` combines feedback terms with hydrostatic restoring compensation on
  the vehicle side. The manipulator side is joint-space feedback with
  configured command limits.
- ``InvDyn`` implements inverse-dynamics control in the computed-torque sense:
  desired state and desired acceleration are mapped through an estimated model
  to actuation, with feedback terms correcting model and state-estimation
  errors. The manipulator model comes from ``Floating-KinDyn-Graph``; the
  vehicle model comes from ``diff_uv``.

Tune a Controller
~~~~~~~~~~~~~~~~~

1. Select the robot from ``Robots`` and its controller from
   ``Robot Control > Controller``.
2. Open ``Robot Control > Controller > Tune controller…``.
3. Edit the gains, select ``Apply``, and check the values shown in the panel.

Waypoint Menu
-------------

The waypoint menu operates on vehicle waypoint missions:

- ``Add``: append the current target pose as a vehicle waypoint.
- ``Delete``: remove a selected waypoint.
- ``Clear``: remove all waypoints and clear visualization.
- ``Stop``: stop execution while keeping the waypoint list.

Joystick in the Interactive Task
--------------------------------

In the ``interactive`` task, the robot starts a joystick reader when the
matching ``/dev/input/jsN`` device exists.

``Share`` switches between:

- direct joystick command publishing, and
- the selected feedback controller.

This is manual joystick command input inside the ``interactive`` task. It is
separate from launching the standalone ``manual`` task.

Manual Task
-----------

Launch:

.. code-block:: shell

   ros2 launch ros2_control_blue_reach_5 robot_system_multi_interface.launch.py task:=manual

The ``manual`` task starts the PS4 joystick teleoperation node. Joystick input is
published directly as commands.

Vehicle controls:

- Left stick vertical: surge.
- Left stick horizontal: sway.
- ``L2`` / ``R2``: heave down/up.
- ``L1`` / ``R1``: roll.
- Right stick vertical: pitch.
- Right stick horizontal: yaw.

Manipulator controls:

- D-pad left/right: ``axis_e`` negative/positive.
- D-pad up/down: ``axis_d`` positive/negative.
- Triangle / X: ``axis_c`` positive/negative.
- Square / Circle: ``axis_b`` positive/negative.
- Right-stick press / left-stick press: grasper ``axis_a`` positive/negative.

Options mode:

- ``Options`` toggles between manipulator joint mode and auxiliary mode.
- In auxiliary mode, D-pad left/right publishes light commands.
- In auxiliary mode, D-pad up/down publishes camera mount pitch commands.

.. _direct_thruster_keyboard_task:

Direct Thruster Keyboard Task
-----------------------------

Launch:

.. code-block:: shell

   ros2 launch ros2_control_blue_reach_5 robot_system_multi_interface.launch.py \
       use_vehicle_hardware:=true \
       use_manipulator_hardware:=false \
       sim_robot_count:=0 \
       task:=direct_thrusters

Keyboard channel mapping:

.. code-block:: text

   u -> channel 0
   i -> channel 1
   o -> channel 2
   p -> channel 3
   h -> channel 4
   j -> channel 5
   k -> channel 6
   l -> channel 7

Neutral PWM is ``1500``. Pressed keys publish active PWM ``1700`` for the
mapped channel. Releasing a key returns the channel to neutral.
