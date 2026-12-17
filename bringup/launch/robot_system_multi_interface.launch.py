# Copyright (C) 2024 Edward Morgan
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU Affero General Public License as published by
# the Free Software Foundation, either version 3 of the License, or (at your
# option) any later version.
# 
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU Affero General Public License for more details.
# 
# You should have received a copy of the GNU Affero General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.

import json
import glob
import os
import math
import shlex
import shutil
import tempfile
import yaml
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, ExecuteProcess, OpaqueFunction, GroupAction, SetEnvironmentVariable, EmitEvent, SetLaunchConfiguration
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.actions import Node as ROSNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

import launch.logging
from bringup.utils.rviz_utils import rviz_file_configure
from bringup.camera_destination import CameraDestination
from bringup.simulation_lifecycle import simulated_components, startup_paused


class Node(ROSNode):
    """Keep the executable's log identity when launch applies its exec prefix."""

    def __init__(self, *, executable, **kwargs):
        super().__init__(executable=executable, exec_name=executable, **kwargs)
from bringup.environment_scene import resolve_environment_scene
from bringup.utils.controller_config import modify_controller_config, controller_spawner_nodes
from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory

# Create a logger for the launch file
logger = launch.logging.get_logger('robot_system_multi_interface_launch')
_launch_resource_lease = None


def _controller_startup_step(next_actions):
    def on_exit(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(
                reason=f'Controller startup failed (exit code {event.returncode})'))]
        return next_actions
    return on_exit


def _plotjuggler_command(buffer_size: str) -> list[str]:
    executable_v4 = shutil.which("plotjuggler4")
    if executable_v4:
        # PJ4 no longer accepts --buffer_size. Its streaming buffer is saved
        # in the application/layout (the identification layout uses 300 s).
        logger.info("Launching PlotJuggler 4; set the streaming buffer in its Sources panel or layout")
        return [executable_v4]
    executable = shutil.which("plotjuggler")
    # Keep the installed launcher intact. In particular, /snap/bin/plotjuggler
    # sets up the Snap runtime and shared-library search paths. Running its
    # internal ELF binary directly is not a supported substitute.
    if not executable and os.access("/snap/bin/plotjuggler", os.X_OK):
        executable = "/snap/bin/plotjuggler"
    # Resolve at execution time so a disabled optional GUI does not require PJ.
    return [executable or "plotjuggler", "--buffer_size", buffer_size]


def _runtime_file_path(file_name: str) -> str:
    runtime_dir = os.path.join(tempfile.gettempdir(), "ros2_control_blue_reach_5")
    os.makedirs(runtime_dir, exist_ok=True)
    return os.path.join(runtime_dir, file_name)


def _resolve_serial_port(serial_port: str, use_manipulator_hardware: bool) -> str:
    if serial_port.lower() != "auto":
        return serial_port

    candidate_patterns = (
        "/dev/serial/by-id/*",
        "/dev/ttyUSB*",
        "/dev/ttyACM*",
    )
    candidates = []
    for pattern in candidate_patterns:
        candidates.extend(sorted(glob.glob(pattern)))

    if candidates:
        selected_port = candidates[0]
        logger.info(f"serial_port:=auto selected {selected_port}")
        return selected_port

    fallback_port = "/dev/ttyUSB0"
    if use_manipulator_hardware:
        logger.warning(
            f"serial_port:=auto found no serial device; falling back to {fallback_port}"
        )
    return fallback_port


def _parse_bool_arg(name: str, value: str) -> bool:
    normalized = value.strip().lower()
    if normalized in {"true", "1", "yes", "on"}:
        return True
    if normalized in {"false", "0", "no", "off"}:
        return False
    raise RuntimeError(f"{name} must be one of: true, false.")


def _simulated_camera_pipeline() -> str:
    return (
        "videotestsrc is-live=true pattern=black "
        "! video/x-raw,width=640,height=480,framerate=30/1 "
        "! videoconvert ! video/x-raw,format=(string)BGR "
        "! appsink name=camera_sink emit-signals=true sync=false async=false max-buffers=1 drop=true"
    )


def _camera_topic_base(robot_prefix: str) -> str:
    return f"/{robot_prefix.rstrip('_')}/camera"


def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(DeclareLaunchArgument(
        "mocap_origin", default_value="-0.170 0.000 0.200 0 0 0",
        description="External mocap reference relative to each robot map: x y z roll pitch yaw; calibrate for the deployment."))
    declared_arguments.extend([
        DeclareLaunchArgument('dynamic_obstacle_source', default_value='scripted_motion'),
        DeclareLaunchArgument('obstacle_source_config', default_value='{}'),
        DeclareLaunchArgument('obstacle_seed', default_value='0'),
    ])
    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_name",
            default_value="dory",
            choices=["dory", "bruce"],
            description="Vehicle visual description; dynamics parameters are configured separately.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "prefix",
            default_value='alpha',
            description="Prefix of the joint names, useful for multi-robot setup.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "serial_port",
            default_value="auto",
            description="Manipulator hardware serial port, or auto to use the first available serial device.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "state_update_frequency",
            default_value="200",
            description="The frequency (Hz) at which the driver updates the state of the robot.",
        )
    )
    declared_arguments.append(DeclareLaunchArgument(
        "hardware_vehicle_sensor_config", default_value="",
        description="Hardware vehicle ROS YAML: measured surface_pressure_pa and depth/attitude variances."))
    declared_arguments.append(DeclareLaunchArgument(
        "state_estimator", default_value="kinematic_kalman",
        choices=["kinematic_kalman", "disturbance_ekf"],
        description="State estimator for all vehicle and arm hardware and simulation components; disturbance EKF is opt-in."))
    declared_arguments.append(DeclareLaunchArgument(
        "calibration_hardware_qualified", default_value="false", choices=["true", "false"],
        description="Enable operator-prepared hardware excitation: calibrated actuators, fixed-base arm or submerged vehicle with DVL."))
    declared_arguments.append(DeclareLaunchArgument(
        "calibration_reports", default_value="[]",
        description="Optional JSON list of legacy calibration reports to import; active models are saved and applied through the calibration menu."))
    declared_arguments.append(DeclareLaunchArgument(
        "sim_vehicle_sensor_config", default_value="",
        description="Optional ROS parameter YAML for simulated vehicle sensor noise; empty uses the example noise profile."))
    declared_arguments.append(DeclareLaunchArgument(
        "sim_control_rate", default_value="",
        description="Simulation-only control/physics rate override in Hz (1..500); blank preserves controller YAML."))
    declared_arguments.append(DeclareLaunchArgument(
        "vehicle_identifier_config", default_value="",
        description="Native identifier ROS YAML, or 'off'. Blank selects the simulation or hardware file in interactive mode."))
    declared_arguments.append(DeclareLaunchArgument(
        "arm_identifier_config", default_value="",
        description="Arm identification YAML, or 'off'. Blank enables simulation identification and validated EKF model updates in interactive mode."))
    declared_arguments.append(DeclareLaunchArgument(
        "arm_joint_locks", default_value="true", choices=["true", "false"],
        description="Enable artificial joint locks on simulated arms; false for unlocked disturbance tests."))
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_manipulator_hardware",
            default_value="false",
            description="Start simulation with a real manipulator hardware in the loop",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_vehicle_hardware",
            default_value="false",
            description="Start simulation with a real vehicle hardware in the loop",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_dvl",
            default_value="false",
            description="Connect to the real DVL driver when using vehicle hardware.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "dvl_host",
            default_value="192.168.2.95",
            description="DVL TCP host used when use_dvl is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "dvl_port",
            default_value="16171",
            description="DVL TCP port used when use_dvl is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_camera",
            default_value="true",
            description="Start camera nodes. Use true, false, or auto. auto follows real vehicle hardware or simulated camera mode.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "camera_source",
            default_value="auto",
            description="Selected /alpha camera source: auto, sim, or real. auto uses sim for simulated vehicles and real for real vehicles or custom camera_pipeline.",
        )
    )
    declared_arguments.append(DeclareLaunchArgument(
        "environment_scene", default_value="default",
        description="Static scene bundle name or absolute world.xacro path; default retains the existing terrain."))
    declared_arguments.append(
        DeclareLaunchArgument(
            "world_frame",
            default_value="world",
            description="Global planning, visualization, and simulated camera reference frame.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "camera_pipeline",
            default_value="",
            description="Optional custom GStreamer pipeline. Must end with appsink name=camera_sink.",
        )
    )
    declared_arguments.extend([
        DeclareLaunchArgument(
            "camera_auto_destination", default_value="true",
            description="Register this computer's IP with BlueOS for the default real camera pipeline.",
        ),
        DeclareLaunchArgument(
            "camera_blueos_url", default_value="http://192.168.2.2:6020",
            description="BlueOS MAVLink Camera Manager API URL.",
        ),
        DeclareLaunchArgument(
            "camera_stream_name", default_value="",
            description="BlueOS camera stream name; empty selects the single local H264 stream.",
        ),
    ])
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_width",
            default_value="480",
            description="Rendered simulated camera image width.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_height",
            default_value="360",
            description="Rendered simulated camera image height.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_rate",
            default_value="10.0",
            description="Rendered simulated camera frame rate in Hz.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_renderer_backend",
            default_value="pyvista",
            description="Sim camera renderer backend: pyvista or open3d.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_max_mesh_triangles",
            default_value="12000",
            description="Per-visual triangle cap for simulated camera rendering. Lower is faster.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_render_all_cameras",
            default_value="true",
            description="Render every simulated camera each frame. Set false to render only the selected feed.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_underwater_effect",
            default_value="true",
            description="Apply underwater tint/haze post-processing to the simulated camera image.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_underwater_haze",
            default_value="0.35",
            description="Underwater haze strength from 0.0 to 1.0 when sim_camera_underwater_effect is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_underwater_tint",
            default_value="0.55",
            description="Underwater blue/green tint strength from 0.0 to 1.0 when sim_camera_underwater_effect is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_underwater_blur",
            default_value="0.0",
            description="Underwater blur strength from 0.0 to 4.0 when sim_camera_underwater_effect is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_underwater_noise",
            default_value="0.0",
            description="Underwater image noise standard deviation from 0.0 to 0.2 when sim_camera_underwater_effect is true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_camera_underwater_vignette",
            default_value="0.0",
            description="Underwater edge darkening strength from 0.0 to 1.0 when sim_camera_underwater_effect is true.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "task",
            default_value="interactive",
            description="Start simulation with a task",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "sim_robot_count",
            default_value="1",
            description="Spawn with n numbers of robot agents",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "same_initial_conditions",
            default_value="false",
            description="Start all simulated UVMS instances with the same initial pose/orientation.",
        )
    )
    declared_arguments.append(DeclareLaunchArgument("sim_startup_pause", default_value="auto",
        description="Pause interactive simulation until an explicit valid motion action; false permits free drift."))
    declared_arguments.append(
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Global GUI switch. Set false to disable RViz, RViz overlays, and PlotJuggler.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Start RViz2 automatically with this launch file.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "record_data",
            default_value="false",
            description="record robot data",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "recording_directory",
            default_value=os.path.expanduser("~/ros_ws/recordings"),
            description="Root folder for recording sessions and companion media.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "mode_enabled",
            default_value="true",
            description="Start the task-specific simlab control node.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_mocap",
            default_value="false",
            description="Start the OptiTrack bridge and mocap publisher.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_plotjuggler",
            default_value="true",
            description="Start PlotJuggler.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "plotjuggler_buffer_size",
            default_value="10",
            description="PlotJuggler 3 streaming buffer length in seconds (minimum 10). PlotJuggler 4 uses its Sources-panel setting instead.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_overlay_text",
            default_value="true",
            description="Start the RViz overlay text bridge.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_collision_contact",
            default_value="false",
            description="Start collision and clearance visualization.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "interactive_fcl_update_rate",
            default_value="10.0",
            description="Interactive controller FCL update rate in Hz. Set 0 to disable periodic FCL updates.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_voxelviz",
            default_value="false",
            description="Start voxelized environment visualization. Off by default; enable for RViz voxel debugging.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_planner_action_server",
            default_value="false",
            description="Start the planner action server even without the interactive controller.",
        )
    )

    # These processes mostly solve small control/estimation matrices. Large BLAS
    # thread pools spin between callbacks and compete with the ROS executors.
    # Configure children before numpy/scipy load; retain explicit user settings.
    math_environment = [SetEnvironmentVariable(name, os.environ.get(name, '1'))
                        for name in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS')]
    return LaunchDescription(declared_arguments + math_environment + [
        SetEnvironmentVariable('SIMLAB_LAUNCH_PID', str(os.getpid())),
        # This is launch-wide: actions started later by event handlers must have
        # exactly the same lifetime binding as the initial process actions.
        SetLaunchConfiguration('launch-prefix',
            '/usr/bin/python3 -m simlab.process_lifecycle --exec'),
        SetLaunchConfiguration('launch-prefix-filter', ''),
        OpaqueFunction(function=launch_setup)])

def launch_setup(context, *args, **kwargs):
    if 'vehicle_state_estimator' in getattr(context, 'launch_configurations', {}):
        raise RuntimeError(
            'vehicle_state_estimator was removed; use the single global state_estimator option instead')
    # Admission precedes description publication, controller-manager startup,
    # serial discovery, and all other launch side effects. Keep ownership until
    # this launch process exits, including its child shutdown interval.
    global _launch_resource_lease
    from simlab.process_lifecycle import acquire_launch_lease
    _launch_resource_lease = acquire_launch_lease(context.environment.get('ROS_DOMAIN_ID', '0'))
    # Resolve LaunchConfigurations
    prefix = LaunchConfiguration("prefix").perform(context)
    robot_name = LaunchConfiguration("robot_name").perform(context)
    use_manipulator_hardware = LaunchConfiguration("use_manipulator_hardware").perform(context)
    use_vehicle_hardware = LaunchConfiguration("use_vehicle_hardware").perform(context)
    state_estimator = LaunchConfiguration("state_estimator").perform(context)
    if state_estimator == 'disturbance_ekf' and _parse_bool_arg(
            'use_manipulator_hardware', use_manipulator_hardware):
        raise RuntimeError(
            'state_estimator:=disturbance_ekf is unsupported with physical manipulator hardware; '
            'use state_estimator:=kinematic_kalman or simulated manipulator hardware')
    use_dvl = LaunchConfiguration("use_dvl").perform(context)
    dvl_host = LaunchConfiguration("dvl_host").perform(context)
    dvl_port = LaunchConfiguration("dvl_port").perform(context)
    launch_camera = LaunchConfiguration("launch_camera").perform(context)
    camera_source = LaunchConfiguration("camera_source").perform(context)
    world_frame = LaunchConfiguration("world_frame").perform(context)
    environment_scene_file = resolve_environment_scene(
        LaunchConfiguration("environment_scene").perform(context),
        FindPackageShare("ros2_control_blue_reach_5").perform(context))
    camera_pipeline = LaunchConfiguration("camera_pipeline").perform(context)
    camera_auto_destination = _parse_bool_arg(
        "camera_auto_destination", LaunchConfiguration("camera_auto_destination").perform(context))
    camera_blueos_url = LaunchConfiguration("camera_blueos_url").perform(context)
    camera_stream_name = LaunchConfiguration("camera_stream_name").perform(context)
    custom_camera_pipeline = bool(camera_pipeline.strip())
    sim_camera_width = LaunchConfiguration("sim_camera_width").perform(context)
    sim_camera_height = LaunchConfiguration("sim_camera_height").perform(context)
    sim_camera_rate = LaunchConfiguration("sim_camera_rate").perform(context)
    sim_camera_max_mesh_triangles = LaunchConfiguration("sim_camera_max_mesh_triangles").perform(context)
    sim_camera_render_all_cameras = LaunchConfiguration("sim_camera_render_all_cameras").perform(context)
    sim_camera_underwater_effect = LaunchConfiguration("sim_camera_underwater_effect").perform(context)
    sim_camera_underwater_haze = LaunchConfiguration("sim_camera_underwater_haze").perform(context)
    sim_camera_underwater_tint = LaunchConfiguration("sim_camera_underwater_tint").perform(context)
    sim_camera_underwater_blur = LaunchConfiguration("sim_camera_underwater_blur").perform(context)
    sim_camera_underwater_noise = LaunchConfiguration("sim_camera_underwater_noise").perform(context)
    sim_camera_underwater_vignette = LaunchConfiguration("sim_camera_underwater_vignette").perform(context)
    sim_camera_renderer_backend = LaunchConfiguration("sim_camera_renderer_backend").perform(context).strip().lower()
    if sim_camera_renderer_backend not in {"pyvista", "open3d"}:
        raise RuntimeError("sim_camera_renderer_backend must be one of: pyvista, open3d.")
    resolved_sim_camera_renderer_backend = sim_camera_renderer_backend
    logger.info(f"sim camera renderer backend resolved to {resolved_sim_camera_renderer_backend}")
    task = LaunchConfiguration("task").perform(context)
    serial_port = LaunchConfiguration("serial_port").perform(context)
    state_update_frequency = LaunchConfiguration("state_update_frequency").perform(context)
    gui = LaunchConfiguration("gui").perform(context)
    launch_rviz = LaunchConfiguration("launch_rviz").perform(context)
    sim_robot_count = LaunchConfiguration("sim_robot_count").perform(context)
    same_initial_conditions = LaunchConfiguration("same_initial_conditions").perform(context)
    record_data = LaunchConfiguration("record_data").perform(context)
    record_data_bool = IfCondition(record_data).evaluate(context)
    recording_directory = os.path.abspath(os.path.expanduser(LaunchConfiguration("recording_directory").perform(context)))
    mode_enabled = LaunchConfiguration("mode_enabled").perform(context)
    use_mocap = LaunchConfiguration("use_mocap").perform(context)
    launch_plotjuggler = LaunchConfiguration("launch_plotjuggler").perform(context)
    plotjuggler_buffer_size = LaunchConfiguration("plotjuggler_buffer_size").perform(context)
    launch_overlay_text = LaunchConfiguration("launch_overlay_text").perform(context)
    gui_bool = _parse_bool_arg("gui", gui)
    launch_rviz_bool = gui_bool and _parse_bool_arg("launch_rviz", launch_rviz)
    launch_rviz_text = "true" if launch_rviz_bool else "false"
    launch_overlay_text_bool = launch_rviz_bool and _parse_bool_arg("launch_overlay_text", launch_overlay_text)
    launch_overlay_text_text = "true" if launch_overlay_text_bool else "false"
    launch_plotjuggler_bool = gui_bool and _parse_bool_arg("launch_plotjuggler", launch_plotjuggler)
    launch_plotjuggler_text = "true" if launch_plotjuggler_bool else "false"
    launch_collision_contact = LaunchConfiguration("launch_collision_contact").perform(context)
    interactive_fcl_update_rate = LaunchConfiguration("interactive_fcl_update_rate").perform(context)
    launch_voxelviz = LaunchConfiguration("launch_voxelviz").perform(context)
    launch_planner_action_server = LaunchConfiguration("launch_planner_action_server").perform(context)
    task = task.lower()
    use_pwm = str(task in {'direct_thrusters'})
    valid_tasks = {'interactive', 'manual', 'joint', 'direct_thrusters'}
    use_manipulator_hardware_bool = IfCondition(use_manipulator_hardware).evaluate(context)
    use_vehicle_hardware_bool = IfCondition(use_vehicle_hardware).evaluate(context)
    serial_port = _resolve_serial_port(serial_port, use_manipulator_hardware_bool)

    if task not in valid_tasks:
        raise RuntimeError(
            f"Unsupported task '{task}'. Expected one of: {', '.join(sorted(valid_tasks))}."
        )

    startup_option = LaunchConfiguration("sim_startup_pause").perform(context).lower()
    startup_pause = startup_paused(task, startup_option)

    # Define the robot description command
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("ros2_control_blue_reach_5"),
                    "xacro",
                    "robot_system_multi_interface.urdf.xacro",
                ]
            ),
            " ",
            "prefix:=",
            prefix,
            " ",
            "serial_port:=",
            serial_port,
            " ",
            "state_update_frequency:=",
            state_update_frequency,
            " ",
            "use_manipulator_hardware:=",
            use_manipulator_hardware,
            " ",
            "arm_joint_locks:=",
            LaunchConfiguration("arm_joint_locks").perform(context),
            " ",
            "use_vehicle_hardware:=",
            use_vehicle_hardware,
            " ",
            "record_data:=",
            record_data,
            " ",
            "task:=",
            task,
            " ",
            "sim_robot_count:=",
            sim_robot_count,
            " ",
            "same_initial_conditions:=",
            same_initial_conditions,
            " ",
            "world_frame:=",
            world_frame,
            " ",
            "environment_scene_file:=",
            shlex.quote(environment_scene_file),
            " ",
            "use_pwm:=",
            use_pwm,
            " ",
            "use_dvl:=",
            use_dvl,
            " ",
            "state_estimator:=",
            state_estimator,
            " ",
            "sim_startup_pause:=", str(startup_pause).lower(), " ",
            "manual_control:=",
            str(task in {'manual', 'direct_thrusters'}).lower(),
            " ",
            "dvl_host:=",
            dvl_host,
            " ",
            "dvl_port:=",
            dvl_port,
            " ",
            "robot_name:=",
            robot_name,
        ]
    ).perform(context)

    from bringup.model_store import launch_models
    baseline_model_path = os.path.join(get_package_share_directory("simlab"), "dynamics_profiles", "dory_alpha.json")
    with open(baseline_model_path) as model_stream:
        baseline_model = json.load(model_stream)
    requested_state_estimator = state_estimator
    robot_description_content, state_estimator, initial_active_models = launch_models(
        robot_description_content, requested_state_estimator,
        LaunchConfiguration("calibration_reports").perform(context), baseline_model)
    if state_estimator != requested_state_estimator:
        logger.warning("EKF requested without a complete validated active model; starting kinematic Kalman. Calibrate and Apply validated models from the menu before enabling EKF.")
    robot_description_parameter = ParameterValue(robot_description_content, value_type=str)
    robot_description = {"robot_description": robot_description_parameter}
    robot_controllers_read = PathJoinSubstitution(
        [
            FindPackageShare("ros2_control_blue_reach_5"),
            "config",
            "robot_multi_interface_forward_controllers.yaml",
        ]
    )
    # resolve PathJoinSubstitution to a string
    robot_controllers_read_file = str(robot_controllers_read.perform(context))
    runtime_tag = f"{task}_{sim_robot_count}_{os.getpid()}"
    robot_controllers_modified_file = _runtime_file_path(
        f"robot_multi_interface_forward_controllers_{runtime_tag}.yaml"
    )

    use_mocap_bool = IfCondition(use_mocap).evaluate(context)
    launch_planner_action_server_bool = IfCondition(launch_planner_action_server).evaluate(context)
    robot_prefixes, robot_base_links, robot_ix, no_robots = modify_controller_config(use_vehicle_hardware_bool,
                                                                                 use_manipulator_hardware_bool,
                                                                                  robot_controllers_read_file,
                                                                                    robot_controllers_modified_file,
                                                                                      int(sim_robot_count))
    # Explicit disjoint joint lists avoid native broadcaster alias collisions.
    estimated_joints, auxiliary_joints = [], []
    for joint in ET.fromstring(robot_description_content).findall('ros2_control/joint'):
        interfaces = {item.attrib['name'] for item in joint.findall('state_interface')}
        if {'filtered_position', 'filtered_velocity'} <= interfaces:
            estimated_joints.append(joint.attrib['name'])
        elif 'position' in interfaces:
            auxiliary_joints.append(joint.attrib['name'])
    with open(robot_controllers_modified_file) as stream:
        controller_config = yaml.safe_load(stream)
    controller_config['estimated_joint_state_broadcaster']['ros__parameters']['joints'] = estimated_joints
    controller_config['auxiliary_joint_state_broadcaster']['ros__parameters']['joints'] = auxiliary_joints
    # These immutable node arguments belong in startup configuration. Passing
    # --controller-ros-args makes the spawner set a manager parameter remotely
    # while holding its shared lock; a lost response can stall every controller.
    broadcaster_remaps = {
        'joint_state_broadcaster': '/joint_state_broadcaster/dynamic_joint_states:=/dynamic_joint_states',
        'estimated_joint_state_broadcaster': '/estimated_joint_state_broadcaster/joint_states:=/joint_states',
        'auxiliary_joint_state_broadcaster': '/auxiliary_joint_state_broadcaster/joint_states:=/joint_states',
    }
    for controller, remap in broadcaster_remaps.items():
        controller_config['controller_manager']['ros__parameters'][controller]['node_options_args'] = [
            '--remap', remap]
    with open(robot_controllers_modified_file, 'w') as stream:
        yaml.safe_dump(controller_config, stream)
    has_real_robot = "robot_real_" in robot_prefixes
    sim_camera_prefixes = [
        prefix for prefix in robot_prefixes
        if prefix != "robot_real_" or not use_vehicle_hardware_bool
    ]
    has_simulated_camera_source = bool(sim_camera_prefixes)
    mixed_camera_prefixes = list(sim_camera_prefixes)
    if use_vehicle_hardware_bool and has_real_robot:
        mixed_camera_prefixes.append("robot_real_")
    has_mixed_camera_sources = has_simulated_camera_source and use_vehicle_hardware_bool and has_real_robot
    camera_pipeline = camera_pipeline.strip()
    camera_source = camera_source.strip().lower()
    if camera_source not in {"auto", "sim", "real"}:
        raise RuntimeError("camera_source must be one of: auto, sim, real.")

    if camera_source == "auto":
        if camera_pipeline:
            resolved_camera_source = "mixed" if has_mixed_camera_sources else "real"
        elif use_vehicle_hardware_bool:
            resolved_camera_source = "mixed" if has_mixed_camera_sources else "real"
        elif has_simulated_camera_source:
            resolved_camera_source = "sim"
        else:
            resolved_camera_source = "none"
    else:
        resolved_camera_source = camera_source

    selected_camera_is_sim = resolved_camera_source == "sim"
    selected_camera_is_mixed = resolved_camera_source == "mixed"
    launch_camera_normalized = launch_camera.strip().lower()
    if launch_camera_normalized == "auto":
        launch_camera_bool = resolved_camera_source in {"sim", "real", "mixed"}
    elif launch_camera_normalized in {"true", "1", "yes", "on"}:
        launch_camera_bool = True
    elif launch_camera_normalized in {"false", "0", "no", "off"}:
        launch_camera_bool = False
    else:
        raise RuntimeError("launch_camera must be one of: auto, true, false.")

    if launch_camera_bool and resolved_camera_source == "none":
        logger.warning(
            "camera_source:=auto found no simulated robot, real robot, or custom camera_pipeline; "
            "camera launch disabled."
        )
        launch_camera_bool = False

    if not camera_pipeline and selected_camera_is_sim:
        camera_pipeline = _simulated_camera_pipeline()

    if launch_camera_bool and selected_camera_is_sim and not has_simulated_camera_source:
        raise RuntimeError("camera_source:=sim requires at least one simulated vehicle camera source.")
    logger.info(
        f"camera_source resolved to {resolved_camera_source}; "
        f"launch_camera={launch_camera_bool}"
    )
    rviz_config_read = PathJoinSubstitution(
        [
            FindPackageShare("ros2_control_blue_reach_5"),
            "rviz",
            "rviz.rviz",
        ]
    )
    # resolve PathJoinSubstitution to a string
    rviz_config_read_file = str(rviz_config_read.perform(context))
    rviz_config_modified_file = _runtime_file_path(f"rviz_{runtime_tag}.rviz")
    
    rviz_file_configure(
        use_vehicle_hardware_bool,
        use_manipulator_hardware_bool,
        robot_prefixes,
        robot_base_links,
        robot_ix,
        rviz_config_read_file,
        rviz_config_modified_file,
        task,
        launch_camera=launch_camera_bool,
        world_frame=world_frame,
    )

    simulation_components = simulated_components(robot_prefixes,
        vehicle_hardware=use_vehicle_hardware_bool,
        manipulator_hardware=use_manipulator_hardware_bool)

    reset_coordinator_proc = ExecuteProcess(
        cmd=[
            "python3",
            "-m",
            "bringup.sim_reset_coordinator",
            "--robots-prefix",
            ",".join(robot_prefixes),
            "--simulated-components", json.dumps(simulation_components),
        ],
        output="screen",
    )

    world_state_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("ros2_control_blue_reach_5"),
                    "xacro",
                    "robot_state_publisher_world.urdf.xacro",
                ]
            ),
            " ",
            "world_frame:=",
            world_frame,
            " ",
            "environment_scene_file:=",
            shlex.quote(environment_scene_file),
        ]
    )

    mocap_origin = [float(v) for v in LaunchConfiguration("mocap_origin").perform(context).split()]
    if len(mocap_origin) != 6 or not all(math.isfinite(v) for v in mocap_origin):
        raise ValueError("mocap_origin requires six finite values: x y z roll pitch yaw")
    mocap_frame_nodes = [Node(
        package="tf2_ros", executable="static_transform_publisher",
        name=f"{prefix}mocap_reference",
        arguments=[item for flag, value in zip(
            ("--x", "--y", "--z", "--roll", "--pitch", "--yaw"), mocap_origin)
            for item in (flag, str(value))] + [
                "--frame-id", prefix + "map", "--child-frame-id", prefix + "mocap_link"],
    ) for prefix in robot_prefixes]

    robot_state_pub_nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name=f"robot_state_publisher_{robot_prefix.rstrip('_')}" + ("_physical" if physical else ""),
            output="both",
            remappings=[
                ("robot_description", f"{robot_prefix.rstrip('_')}/robot_description"),
            ] + ([
                ("joint_states", "/joint_state_broadcaster/joint_states"),
                ("/tf", "/simulation_truth/tf"),
                ("/tf_static", "/simulation_truth/tf_static"),
            ] if physical else []),
            parameters=[{
                "publish_robot_description": False,
                # Preserve the vehicle update cadence for camera articulation.
                "publish_frequency": float(controller_config['controller_manager']['ros__parameters']['update_rate']),
                "robot_description": ParameterValue(Command(
                    [
                        PathJoinSubstitution([FindExecutable(name="xacro")]),
                        " ",
                        PathJoinSubstitution(
                            [
                                FindPackageShare("ros2_control_blue_reach_5"),
                                "xacro",
                                "robot_state_publisher_robot.urdf.xacro",
                            ]
                        ),
                        " ",
                        "prefix:=",
                        robot_prefix,
                        " ",
                        "robot_name:=",
                        robot_name,
                    ]
                ), value_type=str)
            }],
        )
        for robot_prefix in robot_prefixes
        for physical in (False, True)
        if not physical or (launch_camera_bool and robot_prefix in sim_camera_prefixes) or (
            task == "interactive" and not use_vehicle_hardware_bool and not use_manipulator_hardware_bool)
    ]

    # Nodes Definitions
    world_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher_world",
        output="both",
        remappings=[
            ("robot_description", "robot_state_publisher_world/robot_description"),
        ],
        parameters=[{
            "publish_robot_description": False,
            "robot_description": ParameterValue(world_state_description_content, value_type=str),
        }],
    )

    scene_consumers = ["interactive_controller", "planner_action_server_node"]
    if launch_camera_bool and has_simulated_camera_source:
        scene_consumers.append("sim_camera_renderer_node")
    if IfCondition(launch_collision_contact).evaluate(context):
        scene_consumers.append("collision_contact_node")
    if IfCondition(launch_voxelviz).evaluate(context):
        scene_consumers.append("voxelviz_node")

    robot_description_pub_node = Node(
        package="ros2_control_blue_reach_5",
        executable="robot_description_publisher.py",
        name="robot_description_publisher",
        output="screen",
        parameters=[robot_description, {
            "scene_switch_enabled": task == "interactive",
            "scene_consumers": scene_consumers,
            "environment_scene": LaunchConfiguration("environment_scene").perform(context),
            "world_frame": world_frame,
        }],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_modified_file],
        condition=IfCondition(TextSubstitution(text=launch_rviz_text)),
        additional_env={
            "LD_PRELOAD": "/usr/lib/x86_64-linux-gnu/liboctomap.so"
        },
    )

    overlay_text_node = Node(
        package='rviz_2d_overlay_plugins',
        executable='string_to_overlay_text',
        name='string_to_overlay_text_1',
        output='screen',
        parameters=[
            {"string_topic": "chatter"},
            {"fg_color": "b"}, # colors can be: r,g,b,w,k,p,y (red,green,blue,white,black,pink,yellow)
        ],
        condition=IfCondition(TextSubstitution(text=launch_overlay_text_text)),
    )

    rate_override = LaunchConfiguration("sim_control_rate").perform(context).strip()
    control_parameters = [robot_controllers_modified_file, robot_description]
    sensor_config = LaunchConfiguration("sim_vehicle_sensor_config").perform(context).strip()
    if sensor_config:
        sensor_config = os.path.expanduser(sensor_config)
        if use_vehicle_hardware_bool or not os.path.isfile(sensor_config):
            raise RuntimeError("sim_vehicle_sensor_config requires a simulated vehicle and an existing YAML file")
        control_parameters.append(sensor_config)

    hardware_sensor_config = LaunchConfiguration("hardware_vehicle_sensor_config").perform(context).strip()
    if hardware_sensor_config:
        hardware_sensor_config = os.path.expanduser(hardware_sensor_config)
        if not use_vehicle_hardware_bool or not os.path.isfile(hardware_sensor_config):
            raise RuntimeError("hardware_vehicle_sensor_config requires a hardware vehicle and an existing YAML file")
        control_parameters.append(hardware_sensor_config)

    if rate_override:
        rate = int(rate_override)
        if use_vehicle_hardware_bool or use_manipulator_hardware_bool or not 1 <= rate <= 500:
            raise RuntimeError("sim_control_rate requires simulation-only hardware and an integer in [1, 500]")
        # Keep the requested rate in the manager's own generated YAML scope.
        # Runtime timing must still be verified from completed physics steps.
        with open(robot_controllers_modified_file) as stream:
            controller_config = yaml.safe_load(stream)
        controller_config['controller_manager']['ros__parameters']['update_rate'] = rate
        with open(robot_controllers_modified_file, 'w') as stream:
            yaml.safe_dump(controller_config, stream)
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=control_parameters,
        arguments=['--ros-args', '--log-level', 'controller_manager:=WARN'],
        output="both",
    )

    # Joint State Broadcaster Spawner
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    estimated_joint_state_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["estimated_joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    auxiliary_joint_state_spawner = Node(
        package="controller_manager", executable="spawner",
        arguments=["auxiliary_joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # Spawner Nodes
    fts_spawner_nodes = []
    thruster_pwm_spawner_nodes = []
    vehicle_effort_spawner_nodes = []
    manip_effort_spawner_nodes = []

    # Spawn fts and controllers
    for k, robot_i in enumerate(robot_ix):
        robot_fts_spawner_nodes, thruster_pwm_ctrl_spawner, vehicle_effort_ctrl_spawner, manip_effort_ctrl_spawner = controller_spawner_nodes(robot_i, robot_prefixes[k])
        fts_spawner_nodes.extend(robot_fts_spawner_nodes)
        thruster_pwm_spawner_nodes.append(thruster_pwm_ctrl_spawner)
        vehicle_effort_spawner_nodes.append(vehicle_effort_ctrl_spawner)
        manip_effort_spawner_nodes.append(manip_effort_ctrl_spawner)

    # Define other nodes if needed
    run_plotjuggler = ExecuteProcess(
        cmd=_plotjuggler_command(plotjuggler_buffer_size),
        additional_env={'PJ_DISABLE_TELEMETRY': '1'},
        output='screen',
        condition=IfCondition(TextSubstitution(text=launch_plotjuggler_text)),
    )

    # start task selected
    mode = OpaqueFunction(function=lambda context: [])
    mode_params = {
        'robots_prefix': robot_prefixes,
        'no_robot': len(robot_prefixes),
        'no_efforts': 11,
        "use_vehicle_hardware": use_vehicle_hardware_bool,
        "state_estimator": state_estimator,
        "initial_active_models": ParameterValue(json.dumps(initial_active_models), value_type=str),
        "requested_state_estimator": requested_state_estimator,
        "arm_joint_locks": _parse_bool_arg("arm_joint_locks", LaunchConfiguration("arm_joint_locks").perform(context)),
        "calibration_hardware_qualified": _parse_bool_arg("calibration_hardware_qualified", LaunchConfiguration("calibration_hardware_qualified").perform(context)),
        "camera_source": resolved_camera_source,
        "interactive_fcl_update_rate": float(interactive_fcl_update_rate),
        "world_frame": world_frame,
        "robot_description": robot_description_parameter,
        "interactive_action_gate": task == "interactive",
        "sim_startup_pause": startup_pause,
        "simulated_components": ParameterValue(json.dumps(simulation_components), value_type=str),
        "startup_paused_robot_prefixes": ParameterValue(
            ",".join(p for p, parts in simulation_components.items() if startup_pause and parts),
            value_type=str)
    }

    try:
        FindPackageShare("simlab").find("simlab")
    except PackageNotFoundError as e:
        raise RuntimeError(
            "ROS package 'simlab' is not available in the sourced environment. "
            "If its source is in this workspace, run 'colcon build --packages-up-to simlab', "
            "then 'source install/setup.bash' and launch again."
        ) from e

    vehicle_thruster_pwm_ctrl = [n.controller_name for n in thruster_pwm_spawner_nodes]
    vehicle_effort_ctrl = [n.controller_name for n in vehicle_effort_spawner_nodes]
    manipulator_effort_ctrl = [n.controller_name for n in manip_effort_spawner_nodes]

    task_map = {
        'interactive': ('interactive_controller', [*manipulator_effort_ctrl, *vehicle_effort_ctrl]),
        'manual': ('joystick_controller', [*manipulator_effort_ctrl, *vehicle_effort_ctrl]),
        'joint': ('joint_controller', [*manipulator_effort_ctrl, *vehicle_effort_ctrl]),
        'direct_thrusters': ('direct_thruster_controller', [*manipulator_effort_ctrl, *vehicle_thruster_pwm_ctrl]),
    }

    exec_name, start_ctrls = task_map[task]
    coordinated_recording = task == 'interactive' and IfCondition(mode_enabled).evaluate(context)
    mode = Node(
        package='simlab',
        executable=exec_name,
        name=exec_name,
        parameters=[mode_params, {"autostart_recording": record_data_bool and coordinated_recording,
                                  "recording_directory": recording_directory}],
        condition=IfCondition(mode_enabled),
    )

    switch_cmd = ['python3', '-m', 'bringup.activate_controllers',
                  '--controller-manager', '/controller_manager', *start_ctrls]

    switch_proc = ExecuteProcess(
        cmd=switch_cmd,
        output="screen",
        shell=False,
    )
    bag_recorder_node = Node(
        package='simlab',
        executable="bag_recorder_node",
        name="bag_recorder_node",
        parameters=[
            mode_params,
            {"autostart_recording": record_data_bool and not coordinated_recording},
            {"bag_base_dir": recording_directory},
        ],
    )

    if selected_camera_is_mixed and mixed_camera_prefixes:
        camera_prefix = "robot_real_" if "robot_real_" in mixed_camera_prefixes else mixed_camera_prefixes[0]
    elif selected_camera_is_sim and sim_camera_prefixes:
        camera_prefix = sim_camera_prefixes[0]
    elif resolved_camera_source == "real" and has_real_robot:
        camera_prefix = "robot_real_"
    else:
        camera_prefix = next(
            (prefix for prefix in robot_prefixes if prefix != "robot_real_"),
            robot_prefixes[0] if robot_prefixes else "",
        )
    if launch_camera_bool and not selected_camera_is_sim and not custom_camera_pipeline:
        try:
            manager = CameraDestination(camera_blueos_url, camera_stream_name)
            stream = manager.select(manager.request("/streams"))
            camera_pipeline = manager.receiver_pipeline(stream)
            logger.info("Camera receiver selected for BlueOS encoding: "
                        + stream["video_and_stream"]["stream_information"]["configuration"]["encode"])
        except Exception as exc:
            logger.warning(f"Could not discover BlueOS camera encoding; using H264 receiver: {exc}")
    selected_camera_params = {
        "image_topic": f"{_camera_topic_base(camera_prefix)}/image_raw" if selected_camera_is_mixed else "/alpha/image_raw",
        "camera_info_topic": f"{_camera_topic_base(camera_prefix)}/camera_info" if selected_camera_is_mixed else "/alpha/camera_info",
        "frame_id": f"{camera_prefix}camera_link",
        **({"pipeline": camera_pipeline} if camera_pipeline else {}),
    }
    if camera_prefix == "robot_real_" and not selected_camera_is_mixed:
        camera_topic_base = _camera_topic_base(camera_prefix)
        selected_camera_params.update({
            "mirror_image_topic": f"{camera_topic_base}/image_raw",
            "mirror_camera_info_topic": f"{camera_topic_base}/camera_info",
        })

    selected_camera_node = None
    if not selected_camera_is_sim:
        selected_camera_node = Node(
            package="ros2_control_blue_reach_5",
            executable="gstreamer_camera_node",
            name="gstreamer_camera_node",
            output="screen",
            parameters=[selected_camera_params],
        )
    sim_camera_renderer_node = Node(
        package="ros2_control_blue_reach_5",
        executable="sim_camera_renderer_node",
        name="sim_camera_renderer_node",
        output="screen",
        parameters=[{
            "robots_prefix": robot_prefixes,
            "camera_prefixes": mixed_camera_prefixes if selected_camera_is_mixed else sim_camera_prefixes,
            "render_prefixes": sim_camera_prefixes,
            "robot_description": robot_description_parameter,
            "world_frame": world_frame,
            "width": int(sim_camera_width),
            "height": int(sim_camera_height),
            "render_rate": float(sim_camera_rate),
            "renderer_backend": resolved_sim_camera_renderer_backend,
            "sim_camera_max_mesh_triangles": int(sim_camera_max_mesh_triangles),
            "sim_camera_render_all_cameras": _parse_bool_arg("sim_camera_render_all_cameras", sim_camera_render_all_cameras),
            "sim_camera_underwater_effect": _parse_bool_arg("sim_camera_underwater_effect", sim_camera_underwater_effect),
            "sim_camera_underwater_haze": float(sim_camera_underwater_haze),
            "sim_camera_underwater_tint": float(sim_camera_underwater_tint),
            "sim_camera_underwater_blur": float(sim_camera_underwater_blur),
            "sim_camera_underwater_noise": float(sim_camera_underwater_noise),
            "sim_camera_underwater_vignette": float(sim_camera_underwater_vignette),
            "selected_prefix": mixed_camera_prefixes[0] if selected_camera_is_mixed and mixed_camera_prefixes else (sim_camera_prefixes[0] if sim_camera_prefixes else ""),
            "publish_selected_output": selected_camera_is_sim or selected_camera_is_mixed,
        }],
    )

    from simlab.utils.geometry import robot_obstacle_radius
    dynamic_obstacle_sim_node = Node(
        package="simlab",
        executable="dynamic_obstacle_sim_node",
        name="dynamic_obstacle_sim_node",
        output="screen",
        parameters=[{
            "world_frame": world_frame,
            "robot_base_frames": robot_base_links,
            "robot_collision_radius": robot_obstacle_radius(),
            "dynamic_obstacle_source": LaunchConfiguration("dynamic_obstacle_source"),
            "source_config": ParameterValue(LaunchConfiguration("obstacle_source_config"), value_type=str),
            "experiment_seed": ParameterValue(LaunchConfiguration("obstacle_seed"), value_type=int),
        }],
    )

    optitrack_proc = ExecuteProcess(
        cmd=['ros2', 'launch', 'mocap4r2_optitrack_driver', 'optitrack2.launch.py'],
        output='screen',
        shell=False,
    )

    # optitrack_proc = Node(
    #     package='simlab',
    #     executable="motive_publisher",
    #     name="motive_publisher",
    #     parameters=[mode_params],
    # )


    mocap_node = Node(
        package='simlab',
        executable="mocap_publisher",
        name="mocap_publisher",
    )

    mocap_after_optitrack = RegisterEventHandler(
        OnProcessStart(target_action=optitrack_proc, on_start=[mocap_node])
    )

    mesh_collision_node = Node(
        package="simlab",
        executable="collision_contact_node",
        name="collision_contact_node",
        output="screen",
        parameters=[{
            "robot_description": robot_description_parameter,
            "world_frame": world_frame,
        }],
        condition=IfCondition(launch_collision_contact),
    )

    voxelviz_node = Node(
        package="simlab",
        executable="voxelviz_node",
        name="voxelviz_node",
        output="screen",
        parameters=[{
            "robot_description": robot_description_parameter,
            "world_frame": world_frame,
        }],
        condition=IfCondition(launch_voxelviz),
    )


    planner_action_server_node = None
    if task == "interactive" or launch_planner_action_server_bool:
        planner_action_server_node = Node(
            package="simlab",
            executable="planner_action_server_node",
            name="planner_action_server_node",
            output="screen",
            parameters=[{
                "robot_description": robot_description_parameter,
                "world_frame": world_frame,
            }],
        )

    # 1) Collect all spawners in the exact order you want them to complete
    all_spawners = [
        joint_state_broadcaster_spawner,
        *([estimated_joint_state_spawner] if estimated_joints else []),
        *([auxiliary_joint_state_spawner] if auxiliary_joints else []),
        *fts_spawner_nodes,
        *thruster_pwm_spawner_nodes,
        *vehicle_effort_spawner_nodes,
        *manip_effort_spawner_nodes,
    ]

    if not all_spawners:
        raise RuntimeError("No spawners were created")

    # 2) Chain them, so spawner[i+1] starts only after spawner[i] exits
    chain_handlers = []
    for prev, nxt in zip(all_spawners[:-1], all_spawners[1:]):
        chain_handlers.append(
            RegisterEventHandler(
                OnProcessExit(target_action=prev, on_exit=_controller_startup_step([nxt]))
            )
        )

    # 3) When the final spawner exits, run the switch
    switch_after_all = RegisterEventHandler(
        OnProcessExit(target_action=all_spawners[-1], on_exit=_controller_startup_step([switch_proc]))
    )

    # 4) After the switch
    # 4a) start RViz if requested
    def after_controller_activation(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Startup controller activation failed'))]
        return [rviz_node, overlay_text_node]

    rviz_after_switch = RegisterEventHandler(
        OnProcessExit(target_action=switch_proc, on_exit=after_controller_activation))
    simulator_actions = [
        # The control frontend is required for this application's ownership.
        # A failed startup must not leave the rest of a second stack running.
        RegisterEventHandler(OnProcessExit(
            target_action=mode,
            on_exit=[EmitEvent(event=Shutdown(reason='Control frontend exited'))])),
        *mocap_frame_nodes,
        reset_coordinator_proc,
        robot_description_pub_node,
        control_node,
        mode,
        run_plotjuggler,
        Node(package='simlab', executable='effort_visualization',
             name='effort_visualization',
             parameters=[{'robot_description': robot_description_parameter,
                          'robot_prefixes': robot_prefixes}],
             condition=IfCondition(TextSubstitution(text=launch_rviz_text))),
        world_state_pub_node,
        *robot_state_pub_nodes,
        all_spawners[0],
        *chain_handlers,
        switch_after_all,
        rviz_after_switch,
        mesh_collision_node,
        voxelviz_node,
        dynamic_obstacle_sim_node,
        bag_recorder_node,
    ]

    if use_vehicle_hardware_bool:
        simulator_actions.append(ExecuteProcess(
            cmd=[FindExecutable(name="python3"), "-m", "bringup.mavros_telemetry"],
            name="mavros_telemetry", output="screen"))

    if launch_camera_bool:
        if selected_camera_node is not None:
            simulator_actions.append(selected_camera_node)
            if camera_auto_destination and not custom_camera_pipeline:
                simulator_actions.append(ExecuteProcess(
                    cmd=[FindExecutable(name="python3"), "-m", "bringup.camera_destination",
                         "--api-url", camera_blueos_url,
                         "--stream-name", camera_stream_name,
                         "--image-topic", selected_camera_params["image_topic"]],
                    name="camera_destination_discovery",
                    output="screen",
                ))
        if has_simulated_camera_source:
            simulator_actions.append(sim_camera_renderer_node)

    if use_mocap_bool:
        simulator_actions.extend([
            optitrack_proc,
            mocap_after_optitrack,
        ])

    if planner_action_server_node is not None:
        simulator_actions.append(planner_action_server_node)

    identifier_config = LaunchConfiguration("vehicle_identifier_config").perform(context).strip()
    if not identifier_config and task == "interactive":
        identifier_config = os.path.join(get_package_share_directory("ros2_control_blue_reach_5"),
            "config", "vehicle_identification_hardware.yaml" if use_vehicle_hardware_bool
            else "vehicle_identification_constraints.yaml")
    if identifier_config.lower() == "off":
        identifier_config = ""
    if identifier_config:
        executable = os.path.join(get_package_prefix("ros2_control_blue_reach_5"),
                                  "lib", "ros2_control_blue_reach_5", "vehicle_identification_node")
        if not os.path.isfile(identifier_config):
            raise RuntimeError("vehicle_identifier_config must name an existing ROS parameter YAML")
        if not os.path.isfile(executable):
            logger.warning("Optional native identifier is not built; continuing without identification")
        else:
            for prefix in robot_prefixes:
                simulator_actions.append(Node(
                    package="ros2_control_blue_reach_5", executable="vehicle_identification_node",
                    name=prefix+"vehicle_identification", output="screen",
                    parameters=[identifier_config, {"joint": prefix+"IOs",
                        "hardware_measurements": use_vehicle_hardware_bool, "state_estimator": state_estimator}]))


    arm_identifier_config = LaunchConfiguration("arm_identifier_config").perform(context).strip()
    if not arm_identifier_config and task == "interactive":
        arm_identifier_config = os.path.join(get_package_share_directory("ros2_control_blue_reach_5"),
                                            "config", "arm_identification.yaml")
    if arm_identifier_config and arm_identifier_config.lower() != "off":
        if not os.path.isfile(arm_identifier_config):
            raise RuntimeError("arm_identifier_config must name an existing ROS parameter YAML")
        executable = os.path.join(get_package_prefix("ros2_control_blue_reach_5"),
                                  "lib", "ros2_control_blue_reach_5", "arm_identification_node")
        if not os.path.isfile(executable):
            logger.warning("Optional arm identifier is not built; continuing without arm identification")
        else:
            for prefix in robot_prefixes:
                simulator_actions.append(Node(package="ros2_control_blue_reach_5",
                    executable="arm_identification_node", name=prefix+"arm_identification",
                    output="screen", parameters=[arm_identifier_config, {"joint": prefix+"_arm_IOs",
                        "hardware_measurements": use_manipulator_hardware_bool and prefix == "robot_real_",
                        "state_estimator": state_estimator}]))

    # if is_hardware_uvms:
    #     simulator_actions.append(clp_after_switch)

    # Injection is independent of control mode and is never started for hardware.
    if not use_vehicle_hardware_bool and not use_manipulator_hardware_bool:
        for prefix in robot_prefixes:
            simulator_actions.append(Node(
                package="simlab", executable="disturbance_injection_node",
                name=prefix+"disturbance_injection", output="screen",
                parameters=[{"robot_prefix": prefix}]))

    # Define simulator_agent
    simulator_agents = GroupAction(
        actions=simulator_actions,)

    return [simulator_agents]
