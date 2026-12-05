"""ros2 launch phone_bridge phone_bridge.launch.py [params_file:=...] [port:=8765]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('phone_bridge'), 'config',
                                  'phone_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('port', default_value='8765'),
        Node(
            package='phone_bridge',
            executable='phone_bridge',
            name='phone_bridge',
            output='screen',
            parameters=[LaunchConfiguration('params_file'),
                        {'port': ParameterValue(LaunchConfiguration('port'), value_type=int)}],
        ),
    ])
