"""GNSS (serial ZED-F9P + NTRIP), WitMotion compass and a localizer.

  ros2 launch rover_localization localization.launch.py                 # GNSS + compass, RTK
  ros2 launch rover_localization localization.launch.py mode:=phone     # + phone VIO (phone_bridge)
  ros2 launch rover_localization localization.launch.py ntrip:=false
  ros2 launch rover_localization localization.launch.py mapper:=false   # without geo_mapper
  ros2 launch rover_localization localization.launch.py gnss:=false     # GNSS from another driver
                                                                         # (rover_gnss) on /fix
In mode:=phone the phone side comes from phone_bridge (ros2 launch phone_bridge phone_bridge.launch.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = LaunchConfiguration('params')
    default = os.path.join(get_package_share_directory('rover_localization'), 'config',
                           'localization.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=default),
        DeclareLaunchArgument('mode', default_value='gnss_compass',
                              description='gnss_compass (no phone) or phone (VIO + GNSS + compasses)'),
        DeclareLaunchArgument('gnss', default_value='true', description='start f9p_gnss'),
        DeclareLaunchArgument('ntrip', default_value='true', description='RTK corrections'),
        DeclareLaunchArgument('compass', default_value='true', description='start witmotion_compass'),
        DeclareLaunchArgument('mapper', default_value='true',
                              description='geo_mapper: RTK track map, recorded from the monitor'),
        DeclareLaunchArgument('monitor', default_value='true',
                              description='web monitor on http://<Pi>:8080/'),
        Node(package='rover_localization', executable='f9p_gnss', name='f9p_gnss',
             parameters=[params, {'ntrip': ParameterValue(LaunchConfiguration('ntrip'),
                                                          value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('gnss')), output='screen'),
        Node(package='rover_localization', executable='witmotion_compass',
             name='witmotion_compass', parameters=[params],
             condition=IfCondition(LaunchConfiguration('compass')), output='screen'),
        Node(package='rover_localization', executable='gnss_compass_localizer',
             name='gnss_compass_localizer', parameters=[params], output='screen',
             condition=LaunchConfigurationEquals('mode', 'gnss_compass')),
        Node(package='rover_localization', executable='localizer', name='localizer',
             parameters=[params], output='screen',
             condition=LaunchConfigurationEquals('mode', 'phone')),
        Node(package='rover_localization', executable='geo_mapper', name='geo_mapper',
             parameters=[params], condition=IfCondition(LaunchConfiguration('mapper')),
             output='screen'),
        Node(package='rover_localization', executable='monitor', name='monitor',
             parameters=[params], condition=IfCondition(LaunchConfiguration('monitor')),
             output='screen'),
    ])
