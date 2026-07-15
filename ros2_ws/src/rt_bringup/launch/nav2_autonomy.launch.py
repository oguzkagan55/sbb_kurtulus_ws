"""nav2_autonomy.launch.py: Nav2 tabanli otonomi profili - test_video.launch.py'ye paralel, ayrı
bir profil. rt_localization (cift-EKF+navsat) + Nav2 sunuculari (controller/planner/behavior/
bt_navigator + lifecycle_manager) + rt_perception/lane_detector_node + rt_control'un ucu
(nav2_translation_node, drivetrain_node, speed_pid_node) + rt_decision + rt_safety'yi baslatir.
Gazebo/donanim bridge'i (sim.launch.py veya sensors.launch.py) BU dosyaya DAHIL DEGIL - ayri bir
terminalde onceden baslatilmis olmali.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    return env


def _navigation_mode_settings(mode):
    normalized = str(mode).strip().lower()
    common_lifecycle_nodes = [
        'controller_server', 'planner_server', 'behavior_server', 'bt_navigator']
    if normalized == 'static':
        return normalized, True, ['map_server', *common_lifecycle_nodes]
    if normalized == 'mapless':
        return normalized, False, common_lifecycle_nodes
    raise ValueError(
        f"navigation_mode 'static' veya 'mapless' olmalı, gelen: {mode!r}")


def _create_navigation_actions(context, rt_bringup_dir):
    """Seçilen profil için atomik bir Nav2/rota/karar düğüm kümesi oluşturur."""
    mode, include_map_server, lifecycle_nodes = _navigation_mode_settings(
        LaunchConfiguration('navigation_mode').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_param = {'use_sim_time': use_sim_time}

    nav2_params = os.path.join(rt_bringup_dir, 'config', 'nav2_params.yaml')
    route_planner_params = os.path.join(
        rt_bringup_dir, 'config', 'route_planner.yaml')
    decision_params = os.path.join(rt_bringup_dir, 'config', 'decision.yaml')
    mapless_params = os.path.join(rt_bringup_dir, 'config', 'mapless_mode.yaml')
    mode_overrides = [mapless_params] if mode == 'mapless' else []

    nav2_parameter_files = [nav2_params, *mode_overrides, use_sim_time_param]
    route_parameter_files = [route_planner_params, *mode_overrides, use_sim_time_param]
    decision_parameter_files = [decision_params, *mode_overrides, use_sim_time_param]

    actions = []
    if include_map_server:
        # static_layer haritayı ilk costmap configure çağrısından önce almalıdır; lifecycle
        # listesinde map_server bu nedenle başta kalır. Haritasız profilde süreç hiç açılmaz.
        map_yaml = os.path.join(rt_bringup_dir, 'maps', 'track_static.yaml')
        actions.append(Node(
            package='nav2_map_server', executable='map_server', output='screen',
            parameters=[{'yaml_filename': map_yaml}, use_sim_time_param],
            env=_robotaksi_env(),
        ))

    actions.extend([
        Node(
            package='nav2_controller', executable='controller_server', output='screen',
            parameters=nav2_parameter_files, env=_robotaksi_env(),
            remappings=[('/cmd_vel', '/control/nav2_cmd_vel')]
        ),
        Node(
            package='nav2_planner', executable='planner_server', output='screen',
            parameters=nav2_parameter_files, env=_robotaksi_env(),
        ),
        Node(
            package='nav2_behaviors', executable='behavior_server', output='screen',
            parameters=nav2_parameter_files, env=_robotaksi_env(),
            remappings=[('/cmd_vel', '/control/nav2_cmd_vel')]
        ),
    ])

    # Kurulum konumuna bağlı BT yolları YAML'a sabitlenemez. Özel kopyalarda varsayılan
    # planner "DUBIN"dir; bu yığında Nav2'nin stok "GridBased" eklentisi kayıtlı değildir.
    nav_to_pose_bt_xml = os.path.join(
        rt_bringup_dir, 'config', 'behavior_trees', 'navigate_to_pose_robotaksi.xml')
    nav_through_poses_bt_xml = os.path.join(
        rt_bringup_dir, 'config', 'behavior_trees', 'navigate_through_poses_robotaksi.xml')
    actions.extend([
        Node(
            package='nav2_bt_navigator', executable='bt_navigator', output='screen',
            parameters=[*nav2_parameter_files, {
                'default_nav_to_pose_bt_xml': nav_to_pose_bt_xml,
                'default_nav_through_poses_bt_xml': nav_through_poses_bt_xml,
            }],
            env=_robotaksi_env(),
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[
                {'autostart': True, 'node_names': lifecycle_nodes}, use_sim_time_param],
            env=_robotaksi_env(),
        ),
        Node(
            package='rt_planning', executable='route_planner_node.py', output='screen',
            parameters=route_parameter_files, env=_robotaksi_env(),
        ),
        Node(
            package='rt_decision', executable='decision_node.py', output='screen',
            parameters=decision_parameter_files, env=_robotaksi_env(),
        ),
    ])
    return actions


def generate_launch_description():
    rt_bringup_dir = get_package_share_directory('rt_bringup')
    rt_localization_dir = get_package_share_directory('rt_localization')

    # Bu dosya su an SADECE sim.launch.py ile eslesiyor (sensors.launch.py'li gercek-arac
    # profili henuz yazilmadi) - o yuzden varsayilan 'true'. EKF'ler ve Nav2 sunuculari
    # duvar-saatiyle calisirken /scan gibi Gazebo-kaynakli mesajlar sim-saatiyle gelirse
    # aralarinda milyarlarca saniyelik fark olusur ve "Robot is out of bounds of the costmap" /
    # "Message Filter dropping message... earlier than all data in transform cache" ile TUM
    # Nav2 hedeflerini ABORTED eder. Gercek arac profili yazildiginda o launch dosyasi
    # use_sim_time:=false gecmeli.
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    use_sim_time_param = {'use_sim_time': use_sim_time}

    # Karar katmanının dönüş/waypoint hız sınırları ve görev duruşları drivetrain üzerinden
    # uygulanmalıdır. safety_node yine tek aktüasyon kapısıdır; bu yalnız arabiter girdilerini açar.
    nav2_only = LaunchConfiguration('nav2_only')
    nav2_only_arg = DeclareLaunchArgument('nav2_only', default_value='false')
    nav2_only_param = {'nav2_only': ParameterValue(nav2_only, value_type=bool)}

    navigation_mode_arg = DeclareLaunchArgument(
        'navigation_mode',
        default_value='static',
        choices=['static', 'mapless'],
        description=(
            "static: track_static + route_graph; mapless: lidar-only rolling costmaps + "
            "sıralı doğrudan waypoint'ler"),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rt_localization_dir, 'launch', 'dual_ekf_navsat.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    navigation_actions = OpaqueFunction(
        function=_create_navigation_actions, args=[rt_bringup_dir])

    # rt_planning'in mppi_lane_critic'i (LaneKeepingCritic) /perception/lane'i okur - bu dugum
    # eklenmezse kritik sessizce devre disi kalir (veri gelmez, no-op).
    lane_detector_params = os.path.join(rt_bringup_dir, 'config', 'lane_detector.yaml')
    lane_detector_node = Node(
        package='rt_perception', executable='lane_detector_node.py', output='screen',
        parameters=[lane_detector_params, use_sim_time_param], env=_robotaksi_env(),
    )
    nav2_translation_node = Node(
        package='rt_control', executable='nav2_translation_node.py', output='screen',
        parameters=[use_sim_time_param], env=_robotaksi_env(),
    )
    drivetrain_node = Node(
        package='rt_control', executable='drivetrain_node.py', output='screen',
        parameters=[use_sim_time_param, nav2_only_param], env=_robotaksi_env(),
        remappings=[('/control/cmd_speed', '/control/cmd_speed_target')]
    )
    speed_pid_node = Node(
        package='rt_control', executable='speed_pid_node.py', output='screen',
        parameters=[use_sim_time_param], env=_robotaksi_env()
    )
    safety_node = Node(
        package='rt_safety', executable='safety_node', output='screen',
        parameters=[use_sim_time_param], env=_robotaksi_env(),
    )

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROBOTAKSI_ROS_DOMAIN_ID),
        use_sim_time_arg,
        nav2_only_arg,
        navigation_mode_arg,
        localization,
        navigation_actions,
        lane_detector_node,
        nav2_translation_node,
        drivetrain_node,
        speed_pid_node,
        safety_node,
    ])
