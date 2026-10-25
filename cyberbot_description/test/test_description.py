from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

import yaml
import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


PACKAGE = Path(__file__).resolve().parents[1]


def test_ros_description_meshes():
    launch = runpy.run_path(str(PACKAGE / 'launch' / 'description.launch.py'))
    description = launch['load_robot_description']()
    meshes = ET.fromstring(description).findall('.//mesh/uri')
    assert meshes
    for mesh in meshes:
        assert mesh.text.startswith('package://cyberbot_description/')
        assert (PACKAGE / mesh.text.removeprefix('package://cyberbot_description/')).is_file()


def test_sdf_joint_limits():
    model = ET.parse(PACKAGE / 'sdf' / 'robot.sdf').getroot().find('model')
    joints = model.findall('joint')
    assert len(joints) == 10
    for joint in joints:
        axis = joint.find('axis')
        assert axis.find('lower') is None
        assert axis.find('upper') is None
        assert float(axis.findtext('limit/lower')) < 0
        assert float(axis.findtext('limit/upper')) > 0


def test_rviz_status_panel():
    config = yaml.safe_load((PACKAGE / 'rviz' / 'description.rviz').read_text())
    panels = {panel['Class']: panel for panel in config['Panels']}
    assert panels['cyberbot_rviz_plugins/RobotStatusPanel']['Name'] == 'Roboterstatus'
    assert panels['cyberbot_rviz_plugins/RobotCommandsPanel']['Name'] == 'Roboterbefehle'
    dependencies = ET.parse(PACKAGE / 'package.xml').getroot().findall('exec_depend')
    assert 'cyberbot_rviz_plugins' in {dependency.text for dependency in dependencies}


def test_rviz_topics_and_frames():
    config = yaml.safe_load((PACKAGE / 'rviz' / 'description.rviz').read_text())
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'base_footprint'
    displays = {display['Class']: display for display in manager['Displays']}
    robot = displays['rviz_default_plugins/RobotModel']
    assert robot['Description Topic']['Value'] == '/robot_description'
    assert robot['Description Topic']['Durability Policy'] == 'Transient Local'
    scan = displays['rviz_default_plugins/LaserScan']
    assert scan['Enabled']
    assert scan['Topic']['Value'] == '/scan'
    assert scan['Topic']['Reliability Policy'] == 'Best Effort'


@pytest.mark.parametrize('sim_time', ['true', '1', 'false', '0'])
@pytest.mark.parametrize('preview', ['true', '1', 'false', '0'])
def test_ground_defaults_follow_launch_booleans(sim_time, preview):
    launch = runpy.run_path(str(PACKAGE / 'launch' / 'description.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time=sim_time, preview_joint_states=preview)
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    ground = IfCondition(LaunchConfiguration('ground_reference')).evaluate(context)
    use_imu = IfCondition(LaunchConfiguration('body_pose_imu')).evaluate(context)
    assert ground == (sim_time not in ('true', '1'))
    assert use_imu == (preview not in ('true', '1'))
    assert not IfCondition(LaunchConfiguration('odom_reference')).evaluate(context)


@pytest.mark.parametrize('flags,valid', [
    ({}, True),
    ({'odom_reference': 'true'}, True),
    ({'odom_reference': '1'}, True),
    ({'odom_reference': 'true', 'ground_reference': 'false'}, False),
    ({'odom_reference': 'true', 'preview_joint_states': 'true'}, False),
    ({'odom_reference': 'true', 'use_sim_time': 'true'}, False),
    ({'odom_reference': '1', 'use_sim_time': '1'}, False),
])
def test_navigation_requires_real_ground_reference(flags, valid):
    launch = runpy.run_path(str(PACKAGE / 'launch' / 'description.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(flags)
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    if valid:
        assert launch['validate_navigation'](context) == []
    else:
        with pytest.raises(RuntimeError, match='odom_reference requires'):
            launch['validate_navigation'](context)
