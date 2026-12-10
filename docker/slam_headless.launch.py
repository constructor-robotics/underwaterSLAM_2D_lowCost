# Headless version of launch/exampleSlamRun.py: same two nodes and parameters, no RViz.
import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    config = os.path.join(get_package_share_directory('low_cost_underwater_slam'),
                          'config', 'slamSettings.yaml')
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_USE_STDOUT', '1'),
        Node(package='low_cost_underwater_slam', executable='ekfNode', name='ekfNode',
             output='screen', parameters=[config]),
        Node(package='low_cost_underwater_slam', executable='rosSlamTest', name='rosSlamTest',
             output='screen', parameters=[config]),
    ])
