"""Local EKF plus 2D mapping/localization; never starts robot motion."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def navigation_nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    map_file = LaunchConfiguration('map_file').perform(context)
    if mode == 'localization':
        if not map_file or not Path(map_file).is_absolute():
            raise RuntimeError('localization requires map_file:=/absolute/pose_graph_prefix')
        if not all(Path(map_file + suffix).is_file() for suffix in ('.posegraph', '.data')):
            raise RuntimeError('map_file must name a serialized SLAM pose graph (.posegraph/.data)')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    slam = LifecycleNode(
        package='slam_toolbox',
        executable=('async_slam_toolbox_node' if mode == 'mapping'
                    else 'localization_slam_toolbox_node'),
        name='slam_toolbox', namespace='', output='screen',
        parameters=[LaunchConfiguration('slam_config'), {
            'use_sim_time': use_sim_time,
            'mode': mode,
            'map_file_name': map_file,
            # Use RViz's initial-pose tool if starting away from the map origin.
            'map_start_pose': [0.0, 0.0, 0.0],
        }],
        remappings=[('/scan', LaunchConfiguration('scan_topic'))],
    )
    return [
        Node(
            package='robot_localization', executable='ekf_node',
            name='ekf_filter_node', output='screen',
            parameters=[LaunchConfiguration('ekf_config'), {'use_sim_time': use_sim_time}],
            remappings=[('/odom', LaunchConfiguration('odom_topic'))],
        ),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        )),
        slam,
        EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )),
    ]


def generate_launch_description():
    bringup = Path(get_package_share_directory('cyberbot_bringup'))
    description = Path(get_package_share_directory('cyberbot_description'))
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='mapping',
                              choices=['mapping', 'localization']),
        DeclareLaunchArgument('map_file', default_value='',
                              description='Absolute serialized pose-graph prefix, not a map YAML'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Show live map and robot pose; enable on the notebook'),
        DeclareLaunchArgument('description', default_value='true',
                              description='False if robot description/body_pose already run'),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('ekf_config', default_value=str(bringup / 'config' / 'ekf.yaml')),
        DeclareLaunchArgument('slam_config', default_value=str(bringup / 'config' / 'slam.yaml')),
        # Included launch arguments must not overwrite navigation's rviz flag.
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(description / 'launch' / 'description.launch.py')),
            condition=IfCondition(LaunchConfiguration('description')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'ground_reference': 'true', 'odom_reference': 'false',
                'preview_joint_states': 'false', 'rviz': 'false',
            }.items(),
        )]),
        OpaqueFunction(function=navigation_nodes),
        Node(
            package='rviz2', executable='rviz2', name='navigation_rviz', output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
            arguments=['-d', str(bringup / 'config' / 'navigation.rviz')],
            parameters=[{'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
            remappings=[('/scan', LaunchConfiguration('scan_topic'))],
        ),
    ])
