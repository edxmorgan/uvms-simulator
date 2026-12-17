"""Check hardware Xacro's GPIO contract without configuring physical devices."""
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import xacro
import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('manual,dvl,real', [
    ('true', 'false', 'true'),
    ('false', 'true', 'true'),
    ('false', 'false', 'false'),
])
def test_hardware_gpio_count_matches_driver_initialization(manual, dvl, real):
    description = ROOT / 'description/ros2_control/vehicle_system_multi_interface.ros2_control.xacro'
    doc = xacro.parse(f'''<robot name="test" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="{description}"/>
      <xacro:vehicle_system_multi_interface name="real_BlueSystemMultiInterface"
        prefix="robot_real_" serial_port="unused" state_update_frequency="70"
        use_hardware="{real}" world_frame_id="base_link" body_frame_id="robot_real_base_link"
        map_frame_id="robot_real_map" same_initial_conditions="false" use_pwm="false"
        manual_control="{manual}" use_dvl="{dvl}" dvl_host="unused" dvl_port="16171"/>
    </robot>''')
    xacro.process_doc(doc)
    hardware = ET.fromstring(doc.toxml()).find('ros2_control/hardware')
    params = {p.attrib['name']: p.text for p in hardware.findall('param')}
    if real == 'true':
        assert params['manual_control'].lower() == manual
        assert params['use_dvl'].lower() == dvl
    gpio = ET.fromstring(doc.toxml()).find('ros2_control/gpio')
    names = [s.attrib['name'] for s in gpio.findall('state_interface')]
    source = (ROOT / ('hardware/bluerov_system_multi_interface.cpp' if real == 'true'
                      else 'hardware/sim_vehicle_system_multi_interface.cpp')).read_text()
    pattern = (r'expected_gpio_state_interfaces\s*=\s*(\d+)' if real == 'true'
               else r'gpio.state_interfaces.size\(\) != (\d+)')
    expected = int(re.search(pattern, source)[1])
    assert len(names) == len(set(names)) == expected
    navigation = {f'navigation.{name}_valid' for name in ('imu', 'pressure', 'dvl', 'estimator')}
    assert navigation <= set(names) if real == 'true' else not navigation & set(names)
    assert {f'{kind}_acceleration_estimate.{axis}' for kind in ['linear', 'angular']
            for axis in 'xyz'} <= set(names)
    assert len(gpio.findall('command_interface')) == 28
    assert {f'estimator_noise.intensity.{i}' for i in range(6)} <= set(names)
    assert {f'estimated_disturbance.process_covariance.{i}.{j}' for i in range(6) for j in range(6)} <= set(names)
    assert {'estimated_disturbance.'+k for k in ('posterior_time.sec', 'posterior_time.nanosec', 'generation', 'coordinates')} <= set(names)
    assert {'estimator_noise.'+n for n in ['enabled', 'applied_fit_count', 'dropped', 'failed', 'fit_seconds', 'endpoint_step']} <= set(names)
    identification = {'identification.' + name for name in
        ['valid', 'generation', 'step', 'time', 'period', 'depth']
        + [f'attitude.{i}' for i in range(3)]
        + [f'{group}.{i}' for group in ['velocity', 'wrench'] for i in range(6)]}
    assert {n for n in names if n.startswith('identification.')} == identification
    if real == 'false':
        assert {'estimator_model_retained', 'estimator_model_epoch',
                'estimator_model_accepted_time', 'dynamics_time'} <= set(names)
    else:
        assert 'dynamics_time' not in names


@pytest.mark.parametrize('estimator', [None, 'kinematic_kalman', 'disturbance_ekf'])
@pytest.mark.parametrize('real', ['true', 'false'])
def test_vehicle_estimator_parameter_matches_selection(estimator, real):
    description = ROOT / 'description/ros2_control/vehicle_system_multi_interface.ros2_control.xacro'
    selection = '' if estimator is None else f'state_estimator="{estimator}"'
    doc = xacro.parse(f'''<robot name="test" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="{description}"/>
      <xacro:vehicle_system_multi_interface name="Vehicle" prefix="robot_real_"
        serial_port="unused" state_update_frequency="200" use_hardware="{real}"
        world_frame_id="base_link" body_frame_id="robot_real_base_link"
        map_frame_id="robot_real_map" same_initial_conditions="false"
        use_pwm="false" use_dvl="false" dvl_host="unused" dvl_port="16171" {selection}/>
    </robot>''')
    xacro.process_doc(doc)
    hardware = ET.fromstring(doc.toxml()).find('ros2_control/hardware')
    params = {p.attrib['name']: p.text for p in hardware.findall('param')}
    assert params['state_estimator'] == (estimator or 'kinematic_kalman')


@pytest.mark.parametrize('estimator', [None, 'kinematic_kalman', 'disturbance_ekf'])
def test_robot_xacro_forwards_one_estimator_to_all_backends(monkeypatch, estimator):
    import ament_index_python.packages as packages
    installed_share = packages.get_package_share_directory
    monkeypatch.setattr(packages, 'get_package_share_directory',
        lambda name: str(ROOT / 'description') if name == 'ros2_control_blue_reach_5'
        else installed_share(name))
    physical_arm = estimator != 'disturbance_ekf'
    mappings = {'use_vehicle_hardware': 'true',
                'use_manipulator_hardware': str(physical_arm).lower(),
                'sim_robot_count': '2'}
    if estimator is not None:
        mappings['state_estimator'] = estimator
    doc = xacro.process_file(str(ROOT / 'description/xacro/robot_system_multi_interface.urdf.xacro'),
                             mappings=mappings)
    robot = ET.fromstring(doc.toxml())
    hardware = robot.findall('ros2_control/hardware')
    assert len(hardware) == 6  # physical UVMS plus two simulated UVMS instances
    backend_names = ('BlueRov', 'Reach', 'SimVehicle', 'SimReach') if physical_arm else (
        'BlueRov', 'SimVehicle', 'SimReach')
    assert {item.find('plugin').text for item in hardware} == {
        f'ros2_control_blue_reach_5/{name}SystemMultiInterfaceHardware'
        for name in backend_names}
    for item in hardware:
        selections = item.findall("param[@name='state_estimator']")
        assert len(selections) == 1
        assert selections[0].text == (estimator or 'kinematic_kalman')
        assert item.find("param[@name='vehicle_state_estimator']") is None


@pytest.mark.parametrize('vehicle_hardware', ['true', 'false'])
def test_launch_rejects_native_arm_disturbance_before_configuration(monkeypatch, vehicle_hardware):
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    path = ROOT / 'bringup/launch/robot_system_multi_interface.launch.py'
    spec = importlib.util.spec_from_file_location('unsupported_estimator_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr('simlab.process_lifecycle.acquire_launch_lease', lambda _: None)
    monkeypatch.setattr(module, '_resolve_serial_port', lambda *_: pytest.fail('preflight must precede device discovery'))
    monkeypatch.setattr(module, 'modify_controller_config', lambda *_: pytest.fail('preflight must precede config writes'))
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(state_estimator='disturbance_ekf',
        use_manipulator_hardware='true', use_vehicle_hardware=vehicle_hardware)
    with pytest.raises(RuntimeError, match='unsupported with physical manipulator hardware'):
        module.launch_setup(context)


def test_launch_rejects_obsolete_vehicle_estimator_before_admission(monkeypatch):
    import importlib.util
    from launch import LaunchContext
    path = ROOT / 'bringup/launch/robot_system_multi_interface.launch.py'
    spec = importlib.util.spec_from_file_location('obsolete_estimator_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr('simlab.process_lifecycle.acquire_launch_lease',
                        lambda _: pytest.fail('obsolete argument must fail before admission'))
    context = LaunchContext()
    context.launch_configurations['vehicle_state_estimator'] = 'disturbance_ekf'
    with pytest.raises(RuntimeError, match='use the single global state_estimator'):
        module.launch_setup(context)


@pytest.mark.parametrize('mappings,reason', [
    ({'vehicle_state_estimator': 'disturbance_ekf'}, 'vehicle_state_estimator was removed'),
    ({'use_manipulator_hardware': 'true', 'state_estimator': 'disturbance_ekf'},
     'unsupported with physical manipulator hardware'),
])
def test_top_level_xacro_rejects_obsolete_or_unsupported_selection(mappings, reason):
    # Rejection happens before includes, so stale installed resources cannot hide it.
    with pytest.raises(xacro.XacroException, match=reason):
        xacro.process_file(str(ROOT / 'description/xacro/robot_system_multi_interface.urdf.xacro'),
                           mappings=mappings)


def test_installed_estimator_deployment_matches_source():
    """Explicit post-install check; run with UVMS_VERIFY_INSTALLED=1 after staging."""
    import os
    import subprocess
    from ament_index_python.packages import get_package_prefix
    if os.environ.get('UVMS_VERIFY_INSTALLED') != '1':
        pytest.skip('post-install verification requires UVMS_VERIFY_INSTALLED=1')
    prefix = Path(get_package_prefix('ros2_control_blue_reach_5'))
    share = prefix / 'share/ros2_control_blue_reach_5'
    source_launch = ROOT / 'bringup/launch/robot_system_multi_interface.launch.py'
    pairs = [(source_launch, share / 'launch'/source_launch.name),
             (source_launch, prefix / 'lib/python3.12/site-packages/bringup/launch'/source_launch.name)]
    pairs += [(source, share / source.relative_to(ROOT / 'description'))
              for source in (ROOT / 'description').rglob('*.xacro')]
    pairs += [(source, prefix / 'include/ros2_control_blue_reach_5' /
               source.relative_to(ROOT / 'hardware/include'))
              for source in (ROOT / 'hardware/include').rglob('*') if source.is_file()]
    mismatches = [str(destination) for source, destination in pairs
                  if not destination.is_file() or source.read_bytes() != destination.read_bytes()]
    assert not mismatches, 'Missing or stale installed files:\n' + '\n'.join(mismatches)
    build_library = ROOT.parents[1] / 'build/ros2_control_blue_reach_5/libros2_control_blue_reach_5.so'
    installed_library = prefix / 'lib/libros2_control_blue_reach_5.so'
    def build_id(path):
        notes = subprocess.check_output(['readelf', '-n', str(path)], text=True)
        match = re.search(r'Build ID: ([0-9a-f]+)', notes)
        assert match, f'No ELF Build ID: {path}'
        return match.group(1)
    assert build_id(build_library) == build_id(installed_library), 'Installed hardware library is stale'
    dynamic = subprocess.check_output(['readelf', '-d', str(installed_library)], text=True)
    assert str(ROOT.parents[1] / 'build') not in dynamic, 'Installed library retains build RUNPATH'


@pytest.mark.parametrize('real,locks', [
    ('true', 'true'),
    ('false', 'true'),
    ('false', 'false'),
])
def test_arm_disturbance_gpio_contract(real, locks):
    description = ROOT / 'description/ros2_control/robot_system_multi_interface.ros2_control.xacro'
    doc = xacro.parse(f'''<robot name="test" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="{description}"/>
      <xacro:robot_system_multi_interface name="Arm" prefix="robot_1_"
        serial_port="unused" state_update_frequency="100" use_hardware="{real}"
        arm_joint_locks="{locks}"/>
    </robot>''')
    xacro.process_doc(doc)
    hardware = ET.fromstring(doc.toxml()).find('ros2_control/hardware')
    params = {p.attrib['name']: p.text for p in hardware.findall('param')}
    assert params['state_estimator'] == 'kinematic_kalman'
    if real == 'false':
        assert params['arm_joint_locks'].lower() == locks
    else:
        assert 'arm_joint_locks' not in params
    gpio = ET.fromstring(doc.toxml()).find('ros2_control/gpio')
    names = [s.attrib['name'] for s in gpio.findall('state_interface')]
    assert len(names) == len(set(names)) == (190 if real == 'true' else 199)
    assert {'identification.time', 'identification.supported'} <= set(names)
    assert {f'identification.{field}.{i}' for field in ('position', 'velocity', 'impulse', 'valid', 'generation') for i in range(5)} <= set(names)
    assert {f'identification.context.{i}' for i in range(15)} <= set(names)
    assert {f'estimated_disturbance.covariance.{i}.{j}' for i in range(4) for j in range(4)} <= set(names)
    assert {f'estimated_disturbance.process_covariance.{i}.{j}' for i in range(4) for j in range(4)} <= set(names)
    assert {'estimated_disturbance.'+k for k in ('posterior_time.sec', 'posterior_time.nanosec', 'generation', 'coordinates')} <= set(names)
    if real == 'false':
        assert {'estimator_step', 'estimator_valid'} <= set(names)
        assert {f'identification.{field}.{i}' for field in ('position', 'velocity', 'impulse', 'valid', 'generation') for i in range(5)} <= set(names)
        assert {f'identification.context.{i}' for i in range(15)} <= set(names)
        assert {f'estimator_nominal_parameter.{i}' for i in range(81)} <= set(names)
        assert {f'estimated_disturbance.torque.{axis}' for axis in 'edcb'} <= set(names)
        assert {f'estimated_disturbance.variance.torque.{axis}' for axis in 'edcb'} <= set(names)
        assert {f'estimator_joint_locked.{axis}' for axis in 'edcb'} <= set(names)
        assert {f'estimator_joint_at_limit.{axis}' for axis in 'edcb'} <= set(names)
        assert {f'estimator_disturbance_observable.{axis}' for axis in 'edcb'} <= set(names)


def test_recording_and_estimated_tf_broadcasters_are_isolated():
    import yaml
    config = yaml.safe_load((ROOT / 'bringup/config/robot_multi_interface_forward_controllers.yaml').read_text())
    raw = config['joint_state_broadcaster']['ros__parameters']
    assert raw['use_local_topics'] is True
    assert raw['map_interface_to_joint_state']['position'] == 'position'
    assert raw['map_interface_to_joint_state']['velocity'] == 'velocity'
    estimated = config['estimated_joint_state_broadcaster']['ros__parameters']
    assert estimated['interfaces'] == ['filtered_position', 'filtered_velocity']
    assert estimated['use_local_topics'] is True
    auxiliary = config['auxiliary_joint_state_broadcaster']['ros__parameters']
    assert auxiliary['interfaces'] == ['position']
    assert auxiliary['use_local_topics'] is True  # never publish to the raw recording topic


@pytest.mark.parametrize('count', ['1', '2'])
def test_standard_launch_resolves_urdf_before_selecting_feedback_joints(tmp_path, monkeypatch, count):
    import importlib.util
    import yaml
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    path = ROOT / 'bringup/launch/robot_system_multi_interface.launch.py'
    spec = importlib.util.spec_from_file_location('state_boundary_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # This checks generated launch configuration without owning a live DDS domain.
    import simlab.process_lifecycle
    monkeypatch.setattr(simlab.process_lifecycle, 'acquire_launch_lease', lambda _: None)
    monkeypatch.setattr(module, '_runtime_file_path', lambda name: str(tmp_path/name))
    monkeypatch.setattr(module.os, 'kill', lambda *_: pytest.fail('must not signal unrelated processes'))
    # Exercise the actual constructed node parameters with a non-default rate,
    # so a hard-coded 200 Hz or RSP's implicit 20 Hz cannot satisfy the contract.
    requested_rate = 137 + int(count)
    configure_controllers = module.modify_controller_config

    def configure_at_test_rate(*args, **kwargs):
        result = configure_controllers(*args, **kwargs)
        path = next(tmp_path.glob('robot_multi_interface_forward_controllers_*.yaml'))
        config = yaml.safe_load(path.read_text())
        config['controller_manager']['ros__parameters']['update_rate'] = requested_rate
        path.write_text(yaml.safe_dump(config))
        return result

    node_specs = []
    node_actions = []
    exit_handlers = []
    description_commands = []
    make_node = module.Node
    make_exit_handler = module.OnProcessExit
    make_command = module.Command

    def capture_command(*args, **kwargs):
        command = make_command(*args, **kwargs)
        description_commands.append(command)
        return command

    def capture_node(**kwargs):
        node_specs.append(kwargs)
        action = make_node(**kwargs)
        node_actions.append(action)
        return action

    def capture_exit_handler(**kwargs):
        exit_handlers.append(kwargs)
        return make_exit_handler(**kwargs)

    monkeypatch.setattr(module, 'modify_controller_config', configure_at_test_rate)
    monkeypatch.setattr(module, 'Node', capture_node)
    monkeypatch.setattr(module, 'OnProcessExit', capture_exit_handler)
    monkeypatch.setattr(module, 'Command', capture_command)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(use_vehicle_hardware='false', use_manipulator_hardware='false',
        sim_robot_count=count, task='interactive',
        launch_rviz='false', launch_plotjuggler='false', launch_camera='true')
    # Check the launch default and the explicit opt-in through the actual Xacro
    # command construction, independently of copied installed description files.
    estimator = 'kinematic_kalman' if count == '1' else 'disturbance_ekf'
    if count == '2':
        context.launch_configurations['state_estimator'] = estimator
        import json
        reports=[]
        for index in range(1, int(count)+1):
            for subsystem, size in [('vehicle',27),('arm',48),('gripper',3)]:
                path=tmp_path/f'calibration_{index}_{subsystem}.json'
                path.write_text(json.dumps(dict(schema_version=1,state='complete',validated=True,
                    estimator='kinematic_kalman', feedback_controller='PID', model_free_control=True,hardware=False,robot=f'robot_{index}_',subsystem=subsystem,
                    diagnostic=dict(retained_valid=True,retained_parameters=[1.]*size,model_context=[0.]*15))))
                reports.append(str(path))
        context.launch_configurations['calibration_reports']=json.dumps(reports)

    actions = module.launch_setup(context)
    assert actions
    from launch.utilities import perform_substitutions
    robot_command = next(perform_substitutions(context, command.command)
                         for command in description_commands
                         if 'robot_system_multi_interface.urdf.xacro' in
                         perform_substitutions(context, command.command))
    assert f'state_estimator:={estimator}' in robot_command.split()
    config = yaml.safe_load(next(tmp_path.glob('robot_multi_interface_forward_controllers_*.yaml')).read_text())
    estimated = config['estimated_joint_state_broadcaster']['ros__parameters']['joints']
    auxiliary = config['auxiliary_joint_state_broadcaster']['ros__parameters']['joints']
    assert len(estimated) == 5 * int(count)
    assert len(auxiliary) == 9 * int(count)
    assert not set(estimated) & set(auxiliary)
    expected_remaps = {
        'joint_state_broadcaster': '/joint_state_broadcaster/dynamic_joint_states:=/dynamic_joint_states',
        'estimated_joint_state_broadcaster': '/estimated_joint_state_broadcaster/joint_states:=/joint_states',
        'auxiliary_joint_state_broadcaster': '/auxiliary_joint_state_broadcaster/joint_states:=/joint_states',
    }
    for name, remap in expected_remaps.items():
        assert config['controller_manager']['ros__parameters'][name]['node_options_args'] == [
            '--remap', remap]
    broadcasters = [action for spec, action in zip(node_specs, node_actions)
                    if spec.get('executable') == 'spawner']
    assert len(broadcasters) == 3
    for spec in node_specs:
        if spec.get('executable') == 'spawner':
            assert not any('--controller-ros-args' in arg for arg in spec['arguments'])
    # Broadcasters share the same ordered startup as command controllers: only
    # the first is initially launched, and each successful exit starts the next.
    initial_actions = actions[0].get_sub_entities()
    assert broadcasters[0] in initial_actions
    assert all(action not in initial_actions for action in broadcasters[1:])
    startup_handlers = [handler for handler in exit_handlers
                        if callable(handler['on_exit'])
                        and handler['on_exit'].__name__ == 'on_exit']
    for previous, following in zip(broadcasters[:-1], broadcasters[1:]):
        handler = next(h for h in startup_handlers if h['target_action'] is previous)
        from types import SimpleNamespace
        assert handler['on_exit'](SimpleNamespace(returncode=0), context) == [following]
    # Exercise every real chain callback, including the final activation handoff.
    from launch.actions import EmitEvent
    from launch.events import Shutdown
    from types import SimpleNamespace
    assert len(startup_handlers) > len(broadcasters)
    for handler in startup_handlers:
        for returncode in (1, -15):
            result = handler['on_exit'](SimpleNamespace(returncode=returncode), context)
            assert len(result) == 1 and isinstance(result[0], EmitEvent)
            assert isinstance(result[0].event, Shutdown)
            assert str(returncode) in result[0].event.reason
    robot_publishers = {
        spec['name']: spec for spec in node_specs
        if spec.get('package') == 'robot_state_publisher'
        and spec.get('name', '').startswith('robot_state_publisher_robot_')
    }
    expected_names = {f'robot_state_publisher_robot_{i}{suffix}'
                      for i in range(1, int(count) + 1)
                      for suffix in ('', '_physical')}
    assert robot_publishers.keys() == expected_names
    for spec in robot_publishers.values():
        parameters = next(p for p in spec['parameters'] if isinstance(p, dict))
        assert parameters['publish_frequency'] == requested_rate


@pytest.mark.parametrize('model,macro', [
    ('bluerov2/urdf.xacro', 'bluerov2_urdf'),
    ('bluerov2_heavy/urdf.xacro', 'bluerov2_heavy_urdf'),
    ('bluerov2_heavy_reach/bruce_urdf.xacro', 'bluerov2_heavy_reach_urdf'),
    ('bluerov2_heavy_reach/dory_urdf.xacro', 'bluerov2_heavy_reach_urdf'),
])
def test_vehicle_urdf_owns_dvl_mount_for_every_robot(model, macro, monkeypatch):
    import ament_index_python.packages as packages
    installed_share = packages.get_package_share_directory
    monkeypatch.setattr(packages, 'get_package_share_directory',
        lambda name: str(ROOT / 'description') if name == 'ros2_control_blue_reach_5'
        else installed_share(name))
    description = ROOT / 'description/blue/xacro' / model
    prefixes = ['robot_real_', 'robot_1_', 'robot_2_']
    instances = ''.join(f'<xacro:{macro} prefix="{prefix}"/>' for prefix in prefixes)
    doc = xacro.parse(f'''<robot name="test" xmlns:xacro="http://www.ros.org/wiki/xacro">
      <xacro:include filename="{description}"/>{instances}
    </robot>''')
    xacro.process_doc(doc)
    robot = ET.fromstring(doc.toxml())
    for prefix in prefixes:
        assert len(robot.findall(f"link[@name='{prefix}dvl_link']")) == 1
        parents = [joint for joint in robot.findall('joint')
                   if joint.find('child').get('link') == prefix + 'dvl_link']
        assert len(parents) == 1
        mount = parents[0]
        assert mount.get('type') == 'fixed'
        assert mount.find('parent').get('link') == prefix + 'base_link'
        assert [float(x) for x in mount.find('origin').get('xyz').split()] == [-.06, 0., -.105]
        assert [float(x) for x in mount.find('origin').get('rpy').split()] == [0., 0., 0.]
        assert robot.find(f"link[@name='{prefix}camera_link']") is not None

        for sensor in ('imu', 'pressure'):
            joint = robot.find(f"joint[@name='{prefix}{sensor}_joint']")
            assert joint.get('type') == 'fixed'
            assert joint.find('parent').get('link') == prefix + 'base_link'
            assert joint.find('child').get('link') == prefix + sensor + '_link'
