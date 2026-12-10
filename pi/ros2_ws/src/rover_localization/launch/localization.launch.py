"""GNSS (serial ZED-F9P + NTRIP), WitMotion compass and the localizer.

  ros2 launch rover_localization localization.launch.py                 # with NTRIP (RTK)
  ros2 launch rover_localization localization.launch.py ntrip:=false
  ros2 launch rover_localization localization.launch.py gnss:=false     # GNSS from another driver
                                                                         # (rover_gnss) on /fix
The phone side comes from phone_bridge (ros2 launch phone_bridge phone_bridge.launch.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = LaunchConfiguration('params')
    default = os.path.join(get_package_share_directory('rover_localization'), 'config',
                           'localization.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default),
        DeclareLaunchArgument('gnss', default_value='true', description='start f9p_gnss'),
        DeclareLaunchArgument('ntrip', default_value='true', description='RTK corrections'),
        DeclareLaunchArgument('compass', default_value='true', description='start witmotion_compass'),
        Node(package='rover_localization', executable='f9p_gnss', name='f9p_gnss',
             parameters=[params, {'ntrip': ParameterValue(LaunchConfiguration('ntrip'),
                                                          value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('gnss')), output='screen'),
        Node(package='rover_localization', executable='witmotion_compass',
             name='witmotion_compass', parameters=[params],
             condition=IfCondition(LaunchConfiguration('compass')), output='screen'),
        Node(package='rover_localization', executable='localizer', name='localizer',
             parameters=[params], output='screen'),
    ])
