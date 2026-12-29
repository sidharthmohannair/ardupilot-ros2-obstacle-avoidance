"""Start the lidar bridge, MAVROS, the lidar converter and the watch program."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mavros = os.path.join(get_package_share_directory('mavros'), 'launch')
    config = os.path.join(get_package_share_directory('obstacle_avoidance'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='udp://:14550@127.0.0.1:14555'),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[
                '/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            ]),
        Node(
            package='mavros', executable='mavros_node', namespace='mavros', output='screen',
            parameters=[
                os.path.join(mavros, 'apm_pluginlists.yaml'),
                os.path.join(mavros, 'apm_config.yaml'),
                os.path.join(config, 'mavros.yaml'),
                {'fcu_url': LaunchConfiguration('fcu_url')},
            ]),
        Node(package='obstacle_avoidance', executable='lidar_to_ardupilot', output='screen'),
        # Only for fly_with_map: lands the drone if that program dies
        Node(package='obstacle_avoidance', executable='land_if_silent', output='screen'),
    ])
