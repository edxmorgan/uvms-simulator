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
    assert ('dynamics_time' in names) == (real == 'false')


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
