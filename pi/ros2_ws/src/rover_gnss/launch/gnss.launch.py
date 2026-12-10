"""ZED-F9P（ublox_dgnss）と、任意で NTRIP クライアントを起動する。

  ros2 launch rover_gnss gnss.launch.py                 # GNSS だけ（RTK 補正なし）
  ros2 launch rover_gnss gnss.launch.py ntrip:=true     # ~/.config/pixeldepth-rover/ntrip.yaml の接続先から補正を受ける

出力（主なもの）:
  /fix                 sensor_msgs/NavSatFix（高精度の緯度経度、共分散つき）
  /ubx_nav_hp_pos_llh  ublox_ubx_msgs/UBXNavHPPosLLH（h_acc など）
  /ubx_nav_pvt         ublox_ubx_msgs/UBXNavPVT（fix の種類、carr_soln、衛星数、時刻）
  /ubx_nav_status      ublox_ubx_msgs/UBXNavStatus
  /ntrip_client/rtcm   rtcm_msgs/Message（ntrip:=true のとき。ublox_dgnss が購読して F9P に送る）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

DEFAULT_NTRIP_PARAMS = os.path.expanduser('~/.config/pixeldepth-rover/ntrip.yaml')


def _truthy(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _setup(context):
    gnss_params = LaunchConfiguration('gnss_params').perform(context)
    frame_id = LaunchConfiguration('frame_id').perform(context)
    log_level = LaunchConfiguration('log_level').perform(context)
    use_ntrip = _truthy(LaunchConfiguration('ntrip').perform(context))
    ntrip_params = os.path.expanduser(LaunchConfiguration('ntrip_params').perform(context))

    nodes = [
        ComposableNode(
            package='ublox_dgnss_node',
            plugin='ublox_dgnss::UbloxDGNSSNode',
            name='ublox_dgnss',
            parameters=[gnss_params, {'FRAME_ID': frame_id}],
        ),
        ComposableNode(
            package='ublox_nav_sat_fix_hp_node',
            plugin='ublox_nav_sat_fix_hp::UbloxNavSatHpFixNode',
            name='ublox_nav_sat_fix_hp',
        ),
    ]
    if use_ntrip:
        if not os.path.isfile(ntrip_params):
            example = os.path.join(get_package_share_directory('rover_gnss'), 'config',
                                   'ntrip.example.yaml')
            raise RuntimeError(
                f'ntrip:=true ですが {ntrip_params} がありません。'
                f'{example} をコピーして接続先を書いてください（chmod 600）')
        nodes.append(ComposableNode(
            package='ntrip_client_node',
            plugin='ublox_dgnss::NTRIPClientNode',
            name='ntrip_client',
            parameters=[ntrip_params],
        ))

    return [ComposableNodeContainer(
        name='gnss_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        arguments=['--ros-args', '--log-level', log_level],
        composable_node_descriptions=nodes,
        output='screen',
    )]


def generate_launch_description():
    default_gnss = os.path.join(get_package_share_directory('rover_gnss'), 'config',
                                'ublox_f9p.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('gnss_params', default_value=default_gnss,
                              description='ublox_dgnss のパラメータファイル'),
        DeclareLaunchArgument('frame_id', default_value='gnss_antenna',
                              description='GNSS メッセージの header.frame_id'),
        DeclareLaunchArgument('ntrip', default_value='false',
                              description='true で NTRIP クライアントも起動する'),
        DeclareLaunchArgument('ntrip_params', default_value=DEFAULT_NTRIP_PARAMS,
                              description='NTRIP の接続先（パスワードを含むのでリポジトリの外）'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=_setup),
    ])
