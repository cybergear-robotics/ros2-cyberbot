from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock when true',
        ),
        DeclareLaunchArgument(
            'fixed_frame', default_value='base_footprint',
            description='RViz fixed frame',
        ),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='Laser scan topic displayed by this RViz configuration',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='cyberbot_rviz',
            output='screen',
            arguments=[
                '-d', PathJoinSubstitution([
                    FindPackageShare('cyberbot_rviz'),
                    'rviz', 'description.rviz',
                ]),
                '-f', LaunchConfiguration('fixed_frame'),
            ],
            parameters=[{
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool,
                ),
            }],
            remappings=[('/scan', LaunchConfiguration('scan_topic'))],
        ),
    ])
