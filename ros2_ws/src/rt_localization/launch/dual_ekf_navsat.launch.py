# GPS+IMU(+sim govde odometrisi) -> map->odom->base_link TF zincirini kuran cift-EKF +
# navsat_transform baslatici. Tunable'lar rt_bringup/config/'te; bu dosya sadece standart
# robot_localization kablolamasini yapar (ekf_local -> odometry/local, navsat_transform ->
# odometry/gps, ekf_global bu ikisini + IMU'yu birlestirip /odometry/filtered uretir. Statik
# profil bunu kullanır; haritasız profil sabit datumdan bağımsız /odometry/local'i tüketir).
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    return env


def generate_launch_description():
    rt_bringup_dir = get_package_share_directory('rt_bringup')
    ekf_local_params = os.path.join(rt_bringup_dir, 'config', 'ekf_local.yaml')
    ekf_global_params = os.path.join(rt_bringup_dir, 'config', 'ekf_global.yaml')
    navsat_params = os.path.join(rt_bringup_dir, 'config', 'navsat_transform.yaml')

    # Varsayilan 'false' (gercek arac - duvar-saati). Sim'de use_sim_time:=true verilmezse
    # EKF'ler kendi TF/odometri damgalarini duvar-saatiyle yayinlar, ama /scan gibi sensor
    # mesajlari Gazebo'nun sim-saatiyle damgali gelir - bu ikisi arasinda MILYARLARCA SANIYE
    # fark olusur ve "Robot is out of bounds of the costmap"/"Message Filter dropping
    # message... earlier than all data in transform cache" ile Nav2'nin butun hedefleri
    # ABORTED etmesine yol acar.
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='true: Gazebo /clock ile senkron calis (sim). false: duvar-saati (gercek arac).')

    ekf_local_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_node',
        output='screen',
        parameters=[ekf_local_params, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odometry/local')],
        env=_robotaksi_env(),
    )

    ekf_global_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global_node',
        output='screen',
        parameters=[ekf_global_params, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odometry/filtered')],
        env=_robotaksi_env(),
    )

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform_node',
        output='screen',
        parameters=[navsat_params, {'use_sim_time': use_sim_time}],
        remappings=[
            ('imu', '/imu/data'),
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', '/odometry/filtered'),
            ('odometry/gps', '/odometry/gps'),
        ],
        env=_robotaksi_env(),
    )

    return LaunchDescription([
        use_sim_time_arg,
        ekf_local_node,
        ekf_global_node,
        navsat_transform_node,
    ])
