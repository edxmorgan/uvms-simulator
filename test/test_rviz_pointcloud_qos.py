from pathlib import Path

import yaml

from bringup.utils.rviz_utils import rviz_file_configure


def test_generated_pointcloud_displays_match_publishers(tmp_path):
    template = Path(__file__).resolve().parents[1] / "description/rviz/rviz.rviz"
    output = tmp_path / "generated.rviz"
    rviz_file_configure(
        False, False, ["robot_1_"], ["robot_1_base_link"], [1],
        str(template), str(output), "interactive", world_frame="base_link",
    )
    config = yaml.safe_load(output.read_text())
    displays = config['Visualization Manager']['Displays']
    grid = next(d for d in displays if d['Name'] == 'Environment grid')
    assert grid['Topic']['Value'] == '/environment_grid'
    assert grid['Topic']['Durability Policy'] == 'Transient Local'
    assert not any(d.get('Class') == 'rviz_default_plugins/Grid' for d in displays)

    marker_view = next(view for view in config['Visualization Manager']['Views']['Saved']
                       if view['Name'] == 'marker view')
    assert marker_view['Target Frame'] == 'selected_marker_view_frame'
    planned = next(d for d in config['Visualization Manager']['Displays']
                   if d.get('Name') == 'planned waypoints')
    assert planned['Topic']['Depth'] == 100
    assert planned['Topic']['Reliability Policy'] == 'Reliable'
    assert planned['Topic']['Durability Policy'] == 'Transient Local'
    assert planned['Enabled']
    clouds = {
        display["Topic"]["Value"]: display
        for display in config["Visualization Manager"]["Displays"]
        if display.get("Class") == "rviz_default_plugins/PointCloud2"
    }
    for topic in ("/env_voxels_cloud", "/dynamic_voxels_cloud", "/base_pointcloud", "/workspace_pointcloud"):
        assert clouds[topic]["Enabled"] is True
        is_voxel = topic in ("/env_voxels_cloud", "/dynamic_voxels_cloud")
        reliability = "Reliable" if is_voxel else "Best Effort"
        assert clouds[topic]["Topic"]["Reliability Policy"] == reliability
        assert clouds[topic]["Topic"]["Durability Policy"] == ("Transient Local" if is_voxel else "Volatile")
        if not is_voxel:
            assert clouds[topic]['Decay Time']==0.
            assert clouds[topic]['Use Fixed Frame'] is True
            assert clouds[topic]['Selectable'] is False
        if is_voxel:
            assert clouds[topic]['Style'] == 'Points'
            assert clouds[topic]['Size (Pixels)'] == 1
            assert clouds[topic]['Selectable'] is False


def test_reference_displays_are_independent_latest_only_streams(tmp_path):
    template = Path(__file__).resolve().parents[1] / 'description/rviz/rviz.rviz'
    output = tmp_path / 'generated.rviz'
    rviz_file_configure(False, False, ['robot_1_', 'robot_2_'],
        ['robot_1_base_link', 'robot_2_base_link'], [1, 2],
        str(template), str(output), 'interactive')
    displays = yaml.safe_load(output.read_text())['Visualization Manager']['Displays']
    references = [d for d in displays if d.get('Name', '').endswith(' motion reference')]
    assert {d['Topic']['Value'] for d in references} == {
        '/robot_1_/reference/markers', '/robot_2_/reference/markers'}
    for display in references:
        assert display['Class'] == 'rviz_default_plugins/MarkerArray'
        assert display['Topic']['Depth'] == 1
        assert display['Topic']['Reliability Policy'] == 'Best Effort'
        assert display['Topic']['Durability Policy'] == 'Volatile'
        assert display['Topic']['History Policy'] == 'Keep Last'


def test_planned_marker_burst_survives_rviz_subscription_queue():
    import time
    import uuid
    import numpy as np
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from visualization_msgs.msg import Marker
    from simlab.planner_markers import PathPlanner
    from simlab.vehicle_waypoint_mission import VehicleWaypointViz
    from bringup.utils.rviz_utils import rviz_contact_markers_display

    config = {'Visualization Manager': {'Displays': []}}
    rviz_contact_markers_display(config, '/planned_waypoints_marker', 'planned waypoints', depth=100)
    depth = config['Visualization Manager']['Displays'][0]['Topic']['Depth']
    context = Context()
    rclpy.init(context=context, domain_id=167)
    node = rclpy.create_node('marker_burst_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        received = []
        topic = '/marker_burst_' + uuid.uuid4().hex
        pub = node.create_publisher(Marker, topic, QoSProfile(
            depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Marker, topic, received.append, QoSProfile(depth=depth))
        deadline = time.monotonic() + 3.
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(.01)
        assert pub.get_subscription_count() == 1
        planner = PathPlanner(pub, ns='planner/robot_1_', base_id=0)
        mission = VehicleWaypointViz(pub, ns='vehicle_waypoints/robot_1_', base_id=2000)
        stamp = node.get_clock().now().to_msg()
        planner.update_path_viz(stamp, 'world', np.array([[0., 0., 0.], [8., 0., 0.]]))
        mission.clear(stamp, 'world')
        # Reproduce a busy display: all five durable messages arrive before consumption.
        time.sleep(.15)
        deadline = time.monotonic() + 2.
        while len(received) < 5 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert len(received) == 5
        assert any(m.ns == planner.ns and m.id == 0 and m.action == Marker.ADD for m in received)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_effort_displays_use_native_wrench_and_no_legacy_duplicate():
    from bringup.utils.rviz_utils import add_wrench_entries
    config = {'Visualization Manager': {'Displays': []}}
    add_wrench_entries([1, 'real'], config)
    displays = config['Visualization Manager']['Displays']
    for group in displays[:2]:
        for display in group['Displays']:
            if not display['Name'].startswith('vehicle'):
                assert display['Class'] == 'rviz_default_plugins/MarkerArray'
                assert display['Topic']['Value'].endswith('/markers')
                continue
            assert display['Class'] == 'rviz_default_plugins/Wrench'
            assert '/visualization/effort/' in display['Topic']['Value']
    topics = [display['Topic']['Value'] for group in displays[:2] for display in group['Displays']]
    assert len(topics) == len(set(topics))
    assert displays[-2]['Topic']['Value'] == '/effort_visualization/labels'
    assert displays[-1]['Topic']['Value'] == '/effort_visualization/status'

    assert displays[-1]['Topic']['Durability Policy'] == 'Volatile'


def test_pointcloud_generation_removes_saved_nested_reliable_duplicates():
    from bringup.utils.rviz_utils import rviz_point_cloud2
    old = {'Class':'rviz_default_plugins/PointCloud2', 'Name':'old',
           'Topic':{'Value':'base_pointcloud','Reliability Policy':'Reliable'}}
    config={'Visualization Manager':{'Displays':[old.copy(),
        {'Class':'rviz_common/Group','Displays':[old.copy()]}]}}
    rviz_point_cloud2('base','/base_pointcloud',config,True)
    displays=config['Visualization Manager']['Displays']
    assert displays[0]['Displays'] == []
    assert len(displays)==2
    assert displays[1]['Topic']['Reliability Policy']=='Best Effort'
