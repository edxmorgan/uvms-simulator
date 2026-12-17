"""Check launch handoffs and thread limits without starting robot processes."""
import importlib.util
from pathlib import Path

PATH = Path(__file__).resolve().parents[1] / 'bringup/launch/robot_system_multi_interface.launch.py'


def test_launch_conflict_rejected_before_configuration_or_robot_actions():
    import uuid
    from types import SimpleNamespace
    import pytest
    from simlab.process_lifecycle import ResourceLease
    spec = importlib.util.spec_from_file_location('conflicting_launch', PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    domain = int(uuid.uuid4().hex[:8], 16)
    # No launch configuration is supplied: a conflict must exit before even
    # resolving arguments, and therefore before publishing robot_description.
    context = SimpleNamespace(environment={'ROS_DOMAIN_ID': str(domain)})
    with ResourceLease(f'interactive-domain-{domain}'):
        with pytest.raises(RuntimeError, match=f'interactive-domain-{domain}'):
            module.launch_setup(context)


def test_launch_math_thread_defaults_respect_user_environment(monkeypatch):
    from launch import LaunchContext
    from launch.actions import SetEnvironmentVariable
    spec = importlib.util.spec_from_file_location('simulation_launch', PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for name in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'BLIS_NUM_THREADS'):
        monkeypatch.delenv(name, raising=False)
    for override in (None, '2'):
        if override is not None:
            monkeypatch.setenv('OPENBLAS_NUM_THREADS', override)
        context = LaunchContext()
        actions = module.generate_launch_description().entities
        for action in actions:
            if isinstance(action, SetEnvironmentVariable):
                action.execute(context)
        assert context.environment['OPENBLAS_NUM_THREADS'] == (override or '1')
        assert context.environment['MKL_NUM_THREADS'] == '1'
        assert context.environment['BLIS_NUM_THREADS'] == '1'


def test_two_robot_launch_descriptions_are_explicit_xml_strings(monkeypatch, tmp_path):
    """Evaluate the actual launch handoffs, including XML comments with colons."""
    import xml.etree.ElementTree as ET
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    spec = importlib.util.spec_from_file_location('description_launch', PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # This evaluates launch actions without taking ownership of the live domain.
    monkeypatch.setattr('simlab.process_lifecycle.acquire_launch_lease', lambda domain: None)
    context = LaunchContext()
    context.launch_configurations.update({
        'use_vehicle_hardware':'false', 'use_manipulator_hardware':'false',
        'sim_robot_count':'2', 'task':'interactive', 'launch_voxelviz':'true',
        'gui':'false'})
    # Startup must never signal another stack with generic executable names.
    def unexpected_signal(*args):
        raise AssertionError('launch attempted to signal an unrelated process')
    monkeypatch.setattr(module.os, 'kill', unexpected_signal)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    captured = []
    commands = []
    original_process = module.ExecuteProcess
    def process(*args, **kwargs):
        commands.append(kwargs.get('cmd', []))
        return original_process(*args, **kwargs)
    monkeypatch.setattr(module, 'ExecuteProcess', process)
    original_node = module.Node
    def node(*args, **kwargs):
        captured.extend(p for p in kwargs.get('parameters', [])
                        if isinstance(p, dict) and 'robot_description' in p)
        return original_node(*args, **kwargs)
    monkeypatch.setattr(module, 'Node', node)
    monkeypatch.setattr(module, '_runtime_file_path', lambda name: str(tmp_path / name))
    module.launch_setup(context)
    switch = next(cmd for cmd in commands if cmd[:3] == ['python3', '-m', 'bringup.activate_controllers'])
    assert switch[3:5] == ['--controller-manager', '/controller_manager']
    assert len(switch[5:]) == 4
    assert len(captured) >= 10
    descriptions = []
    for parameters in captured:
        description = evaluate_parameters(context, normalize_parameters([
            {'robot_description':parameters['robot_description']}]))[0]['robot_description']
        assert isinstance(description, str)
        assert ET.fromstring(description).tag == 'robot'
        descriptions.append(description)
    assert any('Lumen emitter frames:' in value for value in descriptions)
