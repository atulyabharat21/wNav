"""Gazebo Harmonic world + QBot + bridge + TF."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = get_package_share_directory('wnav')
    world = os.path.join(share, 'worlds', 'warehouse.sdf')
    urdf = open(os.path.join(share, 'urdf', 'qbot.urdf')).read()
    with open(os.path.join(share, 'config', 'warehouse.yaml')) as f:
        x, y, yaw = [str(v) for v in yaml.safe_load(f)['start']]
    gz = PythonLaunchDescriptionSource(os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'))
    headless = LaunchConfiguration('headless')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        IncludeLaunchDescription(gz, launch_arguments={'gz_args': f'-r {world}'}.items(),
                                 condition=UnlessCondition(headless)),
        IncludeLaunchDescription(gz, launch_arguments={
            'gz_args': f'-r -s --headless-rendering {world}'}.items(),
            condition=IfCondition(headless)),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'warehouse', '-name', 'qbot', '-string', urdf,
                        '-x', x, '-y', y, '-z', '0.01', '-Y', yaw]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                          'use_sim_time': True}]),
    ])
