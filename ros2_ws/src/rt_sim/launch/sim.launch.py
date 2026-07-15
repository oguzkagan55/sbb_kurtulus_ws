import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression, PathJoinSubstitution
from launch_ros.actions import Node
import xacro

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'
ROBOTAKSI_GZ_PARTITION = 'robotaksi_71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    env['GZ_PARTITION'] = ROBOTAKSI_GZ_PARTITION
    return env


def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_rt_sim = get_package_share_directory('rt_sim')
    pkg_rt_description = get_package_share_directory('rt_description')
    sensor_bridge_config = os.path.join(pkg_rt_sim, 'config', 'bridge.yaml')
    clock_bridge_config = os.path.join(pkg_rt_sim, 'config', 'clock_bridge.yaml')

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo simulation headless (without GUI)'
    )
    # STATIK_HARITA_PLANI.md SS4: gercek pist provasi icin ic-duvarsiz varyant
    # (track_perimeter.sdf, generate_track.py --walls perimeter ile uretilir). Varsayilan
    # degismedi - mevcut test hatti bit-bit ayni kalir, varyant yalnizca acikca istenince devreye
    # girer (plan R5).
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='track.sdf',
        description='rt_sim/worlds/ altindaki dunya dosyasi adi (orn. track_perimeter.sdf)'
    )

    headless = LaunchConfiguration('headless')
    world_file = PathJoinSubstitution([pkg_rt_sim, 'worlds', LaunchConfiguration('world')])

    # Construct gz_args based on headless parameter
    gz_args = PythonExpression([
        "'-s -r ' + '", world_file, "' if '", headless, "' == 'true' else '-r ' + '", world_file, "'"
    ])
    
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args}.items()
    )
    
    xacro_file = os.path.join(pkg_rt_description, 'urdf', 'robotaksi.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toprettyxml(indent='  ')
    
    # Bu dosya SADECE Gazebo icin - use_sim_time hep true, togglenebilir yapmaya gerek yok
    # (nav2_autonomy.launch.py'nin aksine, o gercek arac profiliyle de paylasilacak). Duvar-saati
    # ile sim-saati arasindaki fark, Nav2'nin TF/costmap hatalariyla hedefleri ABORTED etmesine
    # yol acar - bu yuzden tum dugumler sim-saatini paylasmali.
    use_sim_time_param = {'use_sim_time': True}
    
    return LaunchDescription([
        # ROS_DOMAIN_ID Gazebo Transport trafiğini ayırmaz; ortak /clock iki sim arasında
        # karışırsa TF tamponları sürekli temizlenir ve Nav2 çalışamaz.
        SetEnvironmentVariable('GZ_PARTITION', ROBOTAKSI_GZ_PARTITION),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_rt_sim, 'worlds')),
        headless_arg,
        world_arg,
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher', output='screen', parameters=[{'robot_description': robot_desc}, use_sim_time_param], env=_robotaksi_env()),
        Node(package='ros_gz_sim', executable='create', arguments=['-string', doc.toxml(), '-name', 'robotaksi', '-allow_renaming', 'true', '-z', '0.5'], output='screen', env=_robotaksi_env()),
        # Kamera/lidar dönüşümleri köprünün tek iş parçacığını meşgul edebilir. /clock bu nedenle
        # CLOCK QoS kullanan ayrı bir DDS katılımcısında tutulur; TF hiçbir sensör kuyruğunu
        # beklemez.
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             parameters=[{'config_file': clock_bridge_config}], output='screen',
             env=_robotaksi_env()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge',
             parameters=[{'config_file': sensor_bridge_config}, use_sim_time_param],
             output='screen', env=_robotaksi_env()),
        Node(package='rt_sim', executable='gazebo_cmd_bridge.py', name='gazebo_cmd_bridge', output='screen', parameters=[use_sim_time_param], env=_robotaksi_env()),
        # AckermannSteering eklentisinin /rt_sim/wheel_odometry'si sifir covariance ile gelir
        # (eklentinin gurultu/covariance secenegi yok) - sifir covariance ekf_local_node'un Kalman
        # kazancini sayisal olarak patlatir. Bu dugum covariance enjekte edip
        # /rt_sim/wheel_odometry_cov'a yeniden yayinlar.
        Node(package='rt_sim', executable='wheel_odometry_covariance_node.py', name='wheel_odometry_covariance_node', output='screen', parameters=[use_sim_time_param], env=_robotaksi_env())
    ])
