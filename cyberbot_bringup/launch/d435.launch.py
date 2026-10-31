"""Launch realsense2_camera node."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from os import path

def generate_launch_description():    
    launch_dir = path.join(get_package_share_directory('realsense2_camera'), 'launch')
    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_camera',
            # Provisional forward-facing mount; refine after measuring the camera pose.
            arguments=[
                '--x', '0', '--y', '0', '--z', '0.43',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
            ],
        ),
        TimerAction(
            period=0.5,            
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([launch_dir, '/rs_launch.py']),
                    launch_arguments={
                        'enable_color': 'true',
                        'enable_depth': 'true',
                        'enable_sync': 'true',
                        'pointcloud.enable': 'true',
                        'pointcloud.stream_filter': '2',  # RS2_STREAM_COLOR
                    }.items(),
                ),
           ]
        ),
    ])
