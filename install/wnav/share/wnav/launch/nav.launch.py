"""bind_sensor + planner + navigator. platform:=sim|hardware"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def setup(context):
    share = get_package_share_directory('wnav')
    arg = lambda n: LaunchConfiguration(n).perform(context)
    params = os.path.join(share, 'config', f"{arg('platform')}.yaml")
    extra = {'map_file': arg('map'), 'mode': arg('mode'), 'model': arg('model')}
    with open(arg('map')) as f:
        x, y, yaw = [str(v) for v in yaml.safe_load(f)['start']]
    nodes = [Node(package='wnav', executable=e, parameters=[params, extra], output='screen')
             for e in ('bind_sensor', 'planner', 'navigator')]
    nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                      arguments=['--x', x, '--y', y, '--yaw', yaw,
                                 '--frame-id', 'map', '--child-frame-id', 'odom']))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('wnav')
    return LaunchDescription([
        DeclareLaunchArgument('platform', default_value='sim'),
        DeclareLaunchArgument('mode', default_value='policy'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'config', 'warehouse.yaml')),
        DeclareLaunchArgument('model', default_value=os.path.join(share, 'models', 'policy.npz')),
        OpaqueFunction(function=setup),
    ])
