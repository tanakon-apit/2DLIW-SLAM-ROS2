from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import signal

signal.signal(signal.SIGINT, signal.default_int_handler)


def generate_launch_description():
    share_dir = get_package_share_directory('lvio_2d')
    config_file = LaunchConfiguration('config_file')
    rviz = LaunchConfiguration('rviz')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=os.path.join(share_dir, 'config', 'corridor.yaml')),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(package='lvio_2d', executable='lvio_2d_node', name='lvio_2d_node',
             output='screen', parameters=[{'config_file': config_file}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share_dir, 'launch', 'display.rviz')],
             condition=IfCondition(rviz)),
    ])
