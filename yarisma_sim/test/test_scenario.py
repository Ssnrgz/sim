"""
Static checks of the scenario: they catch the mismatches that make a simulation
"start" but silently misbehave (wrong frame names, a LiDAR config that does not
match the URDF, a stale map, missing world assets).
"""

import importlib.util
import math
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parent.parent
WORLD = PKG / 'worlds' / 'yaris_tunel.world'
import sys  # noqa: E402
sys.path.insert(0, str(PKG))
from yarisma_sim.ackermann import steering_command, yaw_rate  # noqa: E402
from yarisma_sim import world_map  # noqa: E402


def _cfg(name):
    return yaml.safe_load((PKG / 'config' / name).read_text())


@pytest.fixture(scope='module')
def urdf():
    xacro = pytest.importorskip('xacro')
    doc = xacro.process_file(str(PKG / 'urdf' / 'arac.urdf.xacro'))
    return ET.fromstring(doc.toxml())


def _prop(name):
    m = re.search(rf'name="{name}" value="([^"]+)"', (PKG / 'urdf' / 'arac.urdf.xacro').read_text())
    return float(m.group(1))


# ---------------------------------------------------------------- vehicle

def test_plugin_joints_and_frames_exist(urdf):
    joints = {j.get('name') for j in urdf.iter('joint')}
    links = {link.get('name') for link in urdf.iter('link')}
    plugin = next(p for p in urdf.iter('plugin') if p.get('name') == 'ackermann_drive')
    for tag in ('front_left_joint', 'front_right_joint', 'rear_left_joint', 'rear_right_joint',
                'left_steering_joint', 'right_steering_joint'):
        assert plugin.findtext(tag) in joints, tag
    assert plugin.findtext('robot_base_frame') in links
    for frame in urdf.iter('frame_name'):
        assert frame.text in links, frame.text


def test_base_footprint_is_on_the_ground(urdf):
    j = next(j for j in urdf.iter('joint') if j.get('name') == 'base_footprint_joint')
    z = float(j.find('origin').get('xyz').split()[2])
    assert z == pytest.approx(_prop('wheel_r'))


def test_odom_tf_switch():
    xacro = pytest.importorskip('xacro')
    for value in ('true', 'false'):
        doc = xacro.process_file(str(PKG / 'urdf' / 'arac.urdf.xacro'),
                                 mappings={'publish_odom_tf': value}).toxml()
        assert f'<publish_odom_tf>{value}</publish_odom_tf>' in doc


def test_velodyne_publishes_on_ros2_topic(urdf):
    # ROS 1 style <topicName> is ignored by the ROS 2 plugin (cloud ends up on ~/out).
    sensor = next(s for s in urdf.iter('sensor') if s.get('name') == 'vlp16')
    plugin = sensor.find('plugin')
    assert plugin.find('topicName') is None
    assert '~/out:=velodyne_points' in [r.text for r in plugin.iter('remapping')]
    v = sensor.find('ray/scan/vertical')
    assert float(v.findtext('max_angle')) == pytest.approx(math.radians(15), abs=1e-4)


# ---------------------------------------------------------------- twist -> steering

L, MAX = 1.8, 0.55


def test_steering_matches_bicycle_model():
    for v, w in [(2.0, 0.3), (1.0, -0.2), (5.0, 0.05)]:
        s = steering_command(v, w, L, MAX)
        assert yaw_rate(v, s, L) == pytest.approx(w)


def test_reverse_uses_the_same_command():
    # The plugin mirrors steering for v < 0 itself.
    assert steering_command(-1.0, 0.2, L, MAX) == steering_command(1.0, 0.2, L, MAX)


def test_steering_is_clamped_and_safe():
    assert steering_command(0.5, 5.0, L, MAX) == MAX
    assert steering_command(0.5, -5.0, L, MAX) == -MAX
    assert steering_command(0.0, 1.0, L, MAX) == 0.0
    assert steering_command(float('nan'), 1.0, L, MAX) == 0.0


def test_converter_defaults_match_the_urdf():
    src = (PKG / 'scripts' / 'twist_to_ackermann').read_text()
    assert f"'wheelbase', {_prop('wheelbase'):.2f}" in src
    assert f"'max_steer', {_prop('max_steer'):.2f}" in src


# ---------------------------------------------------------------- world and map

def test_world_assets():
    text = WORLD.read_text()
    assert '/home/' not in text, 'absolute path from another machine'
    models = set(re.findall(r'model://([^/<]+)', text))
    assert models <= {'drc_practice_orange_jersey_barrier', 'drc_practice_white_jersey_barrier'}
    ET.parse(WORLD)


def test_map_is_generated_from_the_world(tmp_path):
    meta = yaml.safe_load((PKG / 'maps' / 'yaris_tunel.yaml').read_text())
    band = _cfg('pointcloud_to_laserscan.yaml')['pointcloud_to_laserscan']['ros__parameters']
    # band of the scan relative to the ground: base_link is wheel_r above it
    lo, hi = band['min_height'] + _prop('wheel_r'), band['max_height'] + _prop('wheel_r')
    grid, origin, _ = world_map.rasterize(str(WORLD), meta['resolution'], (lo, hi))
    world_map.write_map(grid, origin, meta['resolution'], str(tmp_path / 'm'))
    assert (tmp_path / 'm.pgm').read_bytes() == (PKG / 'maps' / 'yaris_tunel.pgm').read_bytes(), \
        'maps/yaris_tunel.* is stale: run scripts/world_to_map'


def test_map_has_the_start_pose_free():
    grid, origin, _ = world_map.rasterize(str(WORLD), 0.1)
    x, y = 28.10, -18.88
    assert grid[int((y - origin[1]) / 0.1), int((x - origin[0]) / 0.1)] == 0


# ---------------------------------------------------------------- configs agree with the URDF

def test_frames_exist(urdf):
    links = {link.get('name') for link in urdf.iter('link')}
    nav = _cfg('nav2_params.yaml')
    used = {
        'pointcloud_to_laserscan.target_frame':
            _cfg('pointcloud_to_laserscan.yaml')['pointcloud_to_laserscan']['ros__parameters'][
                'target_frame'],
        'ekf.base_link_frame': _cfg('ekf.yaml')['ekf_filter_node']['ros__parameters'][
            'base_link_frame'],
        'slam.base_frame': _cfg('slam_toolbox.yaml')['slam_toolbox']['ros__parameters'][
            'base_frame'],
        'amcl.base_frame_id': nav['amcl']['ros__parameters']['base_frame_id'],
        'bt_navigator.robot_base_frame': nav['bt_navigator']['ros__parameters'][
            'robot_base_frame'],
        'local_costmap.robot_base_frame':
            nav['local_costmap']['local_costmap']['ros__parameters']['robot_base_frame'],
        'global_costmap.robot_base_frame':
            nav['global_costmap']['global_costmap']['ros__parameters']['robot_base_frame'],
        'lio_sam.lidarFrame': _cfg('lio_sam.yaml')['/**']['ros__parameters']['lidarFrame'],
        'lio_sam.baselinkFrame': _cfg('lio_sam.yaml')['/**']['ros__parameters']['baselinkFrame'],
    }
    missing = {k: v for k, v in used.items() if v not in links}
    assert not missing


def test_lidar_resolution_is_consistent(urdf):
    sensor = next(s for s in urdf.iter('sensor') if s.get('name') == 'vlp16')
    h = int(sensor.findtext('ray/scan/horizontal/samples'))
    rings = int(sensor.findtext('ray/scan/vertical/samples'))
    lio = _cfg('lio_sam.yaml')['/**']['ros__parameters']
    assert (lio['Horizon_SCAN'], lio['N_SCAN']) == (h, rings)
    p2l = _cfg('pointcloud_to_laserscan.yaml')['pointcloud_to_laserscan']['ros__parameters']
    assert p2l['angle_increment'] == pytest.approx(2 * math.pi / h, rel=0.01)


def test_planner_respects_the_turning_radius():
    nav = _cfg('nav2_params.yaml')
    r_min = _prop('wheelbase') / math.tan(_prop('max_steer'))
    planner = nav['planner_server']['ros__parameters']['GridBased']
    assert planner['minimum_turning_radius'] >= r_min
    ctrl = nav['controller_server']['ros__parameters']['FollowPath']
    assert ctrl['use_rotate_to_heading'] is False


def test_amcl_starts_at_the_spawn_pose():
    src = (PKG / 'launch' / 'sim.launch.py').read_text()
    start = eval(re.search(r'START = (\{[^}]+\})', src).group(1))  # noqa: S307 (own file)
    p = _cfg('nav2_params.yaml')['amcl']['ros__parameters']['initial_pose']
    assert (p['x'], p['y'], p['yaw']) == pytest.approx(
        (float(start['x']), float(start['y']), float(start['yaw'])))


def test_amcl_uses_the_multiplicative_laser_model():
    # The additive likelihood_field model let AMCL drift 1-4 m along the barrier
    # corridors although the scan fits the map at the true pose (see nav2_params).
    assert _cfg('nav2_params.yaml')['amcl']['ros__parameters']['laser_model_type'] == \
        'likelihood_field_prob'


def test_behavior_trees_have_no_spin():
    for f in (PKG / 'config' / 'behavior_trees').glob('*.xml'):
        assert '<Spin' not in f.read_text(), f.name
    assert 'spin' not in _cfg('nav2_params.yaml')['behavior_server']['ros__parameters'][
        'behavior_plugins']


# ---------------------------------------------------------------- launch files

@pytest.mark.parametrize('name', sorted(p.name for p in (PKG / 'launch').glob('*.launch.py')))
def test_launch_file_loads(name):
    pytest.importorskip('launch')
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), PKG / 'launch' / name)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    try:
        ld = mod.generate_launch_description()
    except Exception as e:  # optional third-party package (sim.repos) not built here
        if 'PackageNotFoundError' in type(e).__name__ and os.environ.get('YARISMA_ALL') != '1':
            pytest.skip(f'{name}: {e}')
        raise
    assert ld.entities
