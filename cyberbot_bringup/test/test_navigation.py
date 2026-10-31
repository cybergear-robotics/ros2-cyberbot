from pathlib import Path
import runpy

import pytest
import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.utilities import visit_all_entities_and_collect_futures
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE = Path(__file__).resolve().parents[1]


def test_rpi_launch_is_sensor_only(monkeypatch):
    module = runpy.run_path(str(PACKAGE / 'launch' / 'init.launch.py'))
    actions = module['generate_launch_description']().entities
    assert len(actions) == 3
    assert all(isinstance(action, IncludeLaunchDescription) for action in actions)
    context = LaunchContext()
    context.extend_locals({'current_launch_file_directory': str(PACKAGE / 'launch')})
    filenames = set()
    for action in actions:
        source = action.launch_description_source
        monkeypatch.setattr(source, '_get_launch_description', lambda _: LaunchDescription())
        source.get_launch_description(context)
        filenames.add(Path(source.location).name)
    assert filenames == {'sllidar.launch.py', 'agent.launch.py', 'd435.launch.py'}


def test_pc_launch_owns_description_by_default(monkeypatch):
    module = runpy.run_path(str(PACKAGE / 'launch' / 'navigation.launch.py'))
    actions = module['generate_launch_description']().entities
    context = LaunchContext()
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['description'] == 'true'
    group = next(action for action in actions if isinstance(action, GroupAction))
    includes = [action for action in group.get_sub_entities()
                if isinstance(action, IncludeLaunchDescription)]
    assert len(includes) == 1
    assert includes[0].condition.evaluate(context)
    source = includes[0].launch_description_source
    monkeypatch.setattr(source, '_get_launch_description', lambda _: LaunchDescription())
    source.get_launch_description(context)
    assert Path(source.location).name == 'description.launch.py'


def test_description_does_not_disable_navigation_rviz(monkeypatch):
    module, context, _ = load_launch(monkeypatch, rviz='true')
    group = next(action for action in module['generate_launch_description']().entities
                 if isinstance(action, GroupAction))
    include = next(action for action in group.get_sub_entities()
                   if isinstance(action, IncludeLaunchDescription))
    monkeypatch.setattr(include.launch_description_source, '_get_launch_description',
                        lambda _: LaunchDescription())
    visit_all_entities_and_collect_futures(group, context)
    assert context.launch_configurations['rviz'] == 'true'


def test_ekf_inputs_and_tf():
    config = yaml.safe_load((PACKAGE / 'config' / 'ekf.yaml').read_text())
    params = config['ekf_filter_node']['ros__parameters']
    assert params['two_d_mode'] and params['publish_tf']
    assert params['world_frame'] == params['odom_frame'] == 'odom'
    assert params['base_link_frame'] == 'base_footprint'
    assert params['odom0'] == '/odom'
    assert params['imu0'] == '/imu/data'
    assert len(params['odom0_config']) == len(params['imu0_config']) == 15
    assert [i for i, value in enumerate(params['odom0_config']) if value] == [6, 7]
    assert [i for i, value in enumerate(params['imu0_config']) if value] == [11]


def test_slam_frames():
    params = yaml.safe_load((PACKAGE / 'config' / 'slam.yaml').read_text())
    params = params['slam_toolbox']['ros__parameters']
    assert (params['map_frame'], params['odom_frame'], params['base_frame']) == (
        'map', 'odom', 'base_footprint')
    assert params['scan_topic'] == '/scan'
    assert params['transform_publish_period'] > 0
    assert params['do_loop_closing']


def load_launch(monkeypatch, **overrides):
    module = runpy.run_path(str(PACKAGE / 'launch' / 'navigation.launch.py'))
    context = LaunchContext()
    for action in module['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(overrides)
    captured = []
    for name in ('Node', 'LifecycleNode'):
        original = module['navigation_nodes'].__globals__[name]

        def capture(_original=original, **kwargs):
            captured.append(kwargs)
            return _original(**kwargs)

        monkeypatch.setitem(module['navigation_nodes'].__globals__, name, capture)
    return module, context, captured


@pytest.mark.parametrize('sim_time', ['true', 'false'])
def test_mapping_launch(monkeypatch, sim_time):
    module, context, nodes = load_launch(monkeypatch, use_sim_time=sim_time)
    actions = module['navigation_nodes'](context)
    assert len(actions) == 4  # EKF, activation handler, SLAM, configure event.
    assert {node['executable'] for node in nodes} == {'ekf_node', 'async_slam_toolbox_node'}
    for node in nodes:
        value = node['parameters'][1]['use_sim_time']
        assert isinstance(value, ParameterValue)
        assert value.evaluate(context) == (sim_time == 'true')


def test_activation_only_after_configuration(monkeypatch):
    module, context, _ = load_launch(monkeypatch)
    transitions = []
    original = module['navigation_nodes'].__globals__['OnStateTransition']

    def capture(**kwargs):
        transitions.append(kwargs)
        return original(**kwargs)

    monkeypatch.setitem(module['navigation_nodes'].__globals__, 'OnStateTransition', capture)
    module['navigation_nodes'](context)
    assert len(transitions) == 1
    assert transitions[0]['start_state'] == 'configuring'
    assert transitions[0]['goal_state'] == 'inactive'


@pytest.mark.parametrize('map_file', ['', 'relative/path', '/missing/pose_graph'])
def test_localization_rejects_invalid_map(monkeypatch, map_file):
    module, context, nodes = load_launch(monkeypatch, mode='localization', map_file=map_file)
    with pytest.raises(RuntimeError, match='map_file'):
        module['navigation_nodes'](context)
    assert not nodes


def test_localization_launch(monkeypatch, tmp_path):
    prefix = str(tmp_path / 'room')
    for suffix in ('.posegraph', '.data'):
        Path(prefix + suffix).touch()
    module, context, nodes = load_launch(monkeypatch, mode='localization', map_file=prefix)
    module['navigation_nodes'](context)
    slam = next(node for node in nodes if node['name'] == 'slam_toolbox')
    assert slam['executable'] == 'localization_slam_toolbox_node'
    assert slam['parameters'][1]['mode'] == 'localization'
    assert slam['parameters'][1]['map_file_name'] == prefix
    assert slam['parameters'][1]['map_start_pose'] == [0.0, 0.0, 0.0]


def test_navigation_rviz_layout():
    layout = yaml.safe_load((PACKAGE / 'config' / 'navigation.rviz').read_text())
    manager = layout['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    displays = {display['Class']: display for display in manager['Displays']}
    map_display = displays['rviz_default_plugins/Map']
    assert map_display['Enabled'] and map_display['Value']
    assert map_display['Topic']['Value'] == '/map'
    assert map_display['Topic']['Durability Policy'] == 'Transient Local'
    assert map_display['Topic']['Reliability Policy'] == 'Reliable'
    scan = displays['rviz_default_plugins/LaserScan']
    assert scan['Enabled'] and scan['Topic']['Value'] == '/scan'
    assert scan['Topic']['Reliability Policy'] == 'Best Effort'
    robot = displays['rviz_default_plugins/RobotModel']
    assert robot['Enabled'] and robot['Description Topic']['Value'] == '/robot_description'
    assert robot['Description Topic']['Durability Policy'] == 'Transient Local'
    assert displays['rviz_default_plugins/Axes']['Reference Frame'] == 'base_footprint'
    assert manager['Views']['Current']['Class'] == 'rviz_default_plugins/TopDownOrtho'
    initial_pose = next(tool for tool in manager['Tools']
                        if tool['Class'] == 'rviz_default_plugins/SetInitialPose')
    assert initial_pose['Topic']['Value'] == '/initialpose'


@pytest.mark.parametrize('enabled', ['true', 'false'])
def test_optional_rviz_launch(monkeypatch, enabled):
    module, context, nodes = load_launch(monkeypatch, rviz=enabled, use_sim_time='true')
    module['generate_launch_description']()
    rviz = next(node for node in nodes if node.get('executable') == 'rviz2')
    assert rviz['condition'].evaluate(context) == (enabled == 'true')
    assert rviz['arguments'][0] == '-d'
    assert rviz['arguments'][1].endswith('/config/navigation.rviz')
    assert rviz['parameters'][0]['use_sim_time'].evaluate(context) is True
    context.launch_configurations['scan_topic'] = '/custom/scan'
    assert rviz['remappings'][0][1].perform(context) == '/custom/scan'
