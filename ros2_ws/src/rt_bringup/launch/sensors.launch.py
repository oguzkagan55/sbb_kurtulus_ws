import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    return env


sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from device_probe import load_device_ids, find_serial_port, find_camera


# Kamera ve lidar portlari sabit degil; launch aninda USB kimligiyle bulunur
def launch_sensor_drivers(context):
    devices = load_device_ids()
    camera_device = find_camera(devices['camera']['name_match'], label='C920 kamera')
    lidar_port = find_serial_port(
        devices['lidar']['vid'], devices['lidar']['pid'], label='RPLIDAR A3M1')

    camera_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        output='screen',
        parameters=[{
            'video_device': camera_device,
            'image_width': 640,
            'image_height': 480,
            'pixel_format': 'yuyv',
            'frame_id': 'camera_link',
            'camera_name': 'front_camera'
        }],
        # SISTEM_MIMARISI topic sozlesmesi: /camera/image_raw. usb_cam varsayilan olarak
        # namespace'siz /image_raw yayinlar - remap edilmezse sim'deki (bridge.yaml) adla
        # eslesmez ve lane_detector_node.py hic goruntu almaz.
        remappings=[
            ('image_raw', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ],
        env=_robotaksi_env()
    )

    lidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_node',
        output='screen',
        parameters=[{
            'serial_port': lidar_port,
            'serial_baudrate': 256000, # RPLidar A3 baudrate'i
            'frame_id': 'laser_link',
            'inverted': False,
            'angle_compensate': True,
        }],
        env=_robotaksi_env()
    )
    return [camera_node, lidar_node]


def generate_launch_description():
    # Paket dizinlerini al
    rt_bringup_dir = get_package_share_directory('rt_bringup')
    rt_description_dir = get_package_share_directory('rt_description')
    
    # Argumanlar
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='RViz2 arayuzunu baslat'
    )
    
    rviz_config_file = os.path.join(rt_bringup_dir, 'rviz', 'sensors.rviz')
    
    # 1. Robot Iskeleti (TF ve URDF)
    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rt_description_dir, 'launch', 'description.launch.py')
        )
    )
    
    # 2-3. Kamera + Lidar (portlar launch aninda USB kimligiyle tespit edilir)
    sensor_drivers = OpaqueFunction(function=launch_sensor_drivers)

    # 4. Donanim Arayuzu (Jetson GPIO Kontrolcusu)
    hw_gpio_node = Node(
        package='rt_hw_interface',
        executable='hw_gpio_node.py',
        name='hw_gpio_node',
        output='screen',
        env=_robotaksi_env()
    )

    # 5. Serit Tespiti Düğümü
    lane_detector_node = Node(
        package='rt_perception',
        executable='lane_detector_node.py',
        name='lane_detector_node',
        output='screen',
        env=_robotaksi_env()
    )

    # 6. RViz2 (Eger rviz:=true ise)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        condition=IfCondition(LaunchConfiguration('rviz')),
        env=_robotaksi_env()
    )

    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROBOTAKSI_ROS_DOMAIN_ID),
        rviz_arg,
        description_launch,
        sensor_drivers,
        hw_gpio_node,
        lane_detector_node,
        rviz_node
    ])
