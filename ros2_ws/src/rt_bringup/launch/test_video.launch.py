import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from device_probe import load_device_ids, find_serial_port, find_camera

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    return env


# Kamera ve lidar portlari sabit degil; launch aninda USB kimligiyle bulunur
def launch_sensor_drivers(context):
    devices = load_device_ids()
    camera_device = find_camera(devices['camera']['name_match'], label='C920 kamera')
    lidar_port = find_serial_port(
        devices['lidar']['vid'], devices['lidar']['pid'], label='RPLIDAR A3M1')

    return [
        Node(
            package='rplidar_ros',
            executable='rplidar_composition',
            name='rplidar_composition',
            output='screen',
            parameters=[{
                'serial_port': lidar_port,
                'serial_baudrate': 256000,
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': False,
                'scan_mode': 'Sensitivity'
            }],
            env=_robotaksi_env()
        ),
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='camera_driver',
            output='screen',
            parameters=[{
                'video_device': camera_device,
                'framerate': 30.0,
                'image_width': 640,
                'image_height': 480,
                'pixel_format': 'mjpeg2rgb'
            }],
            # SISTEM_MIMARISI topic sozlesmesi: /camera/image_raw. usb_cam varsayilan olarak
            # namespace'siz /image_raw yayinlar - remap edilmezse sim'deki (bridge.yaml) adla
            # eslesmez ve lane_detector_node.py hic goruntu almaz.
            remappings=[
                ('image_raw', '/camera/image_raw'),
                ('camera_info', '/camera/camera_info'),
            ],
            env=_robotaksi_env()
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROBOTAKSI_ROS_DOMAIN_ID),

        # 1. Donanim Suruculeri (Lidar ve Kamera - portlar dinamik tespit edilir)
        OpaqueFunction(function=launch_sensor_drivers),

        # 2. Algilama (Perception) Dugumleri
        # DIKKAT: lane_detector.yaml'daki kamera geometrisi (yukseklik/egim/HFOV) SIM
        # montajina gore - gercek aractaki C920 montaji olculup ayni dosyada guncellenmeli.
        Node(
            package='rt_perception',
            executable='lane_detector_node.py',
            name='lane_detector_node',
            output='screen',
            parameters=[os.path.join(
                get_package_share_directory('rt_bringup'), 'config', 'lane_detector.yaml')],
            env=_robotaksi_env()
        ),
        Node(
            package='rt_perception',
            executable='lidar_obstacle_node.py',
            name='lidar_obstacle_node',
            output='screen',
            env=_robotaksi_env()
        ),

        # 3. Planlama (Planning) Dugumu
        Node(
            package='rt_planning',
            executable='obstacle_avoider_node.py',
            name='obstacle_avoider_node',
            output='screen',
            env=_robotaksi_env()
        ),

        # 4. Kontrol (Control) Dugumleri
        Node(
            package='rt_control',
            executable='pure_pursuit_node.py',
            name='pure_pursuit_node',
            output='screen',
            env=_robotaksi_env()
        ),
        Node(
            package='rt_control',
            executable='speed_pid_node.py',
            name='speed_pid_node',
            output='screen',
            env=_robotaksi_env()
        ),

        # 5. Guvenlik (Safety Muxer) Dugumu
        Node(
            package='rt_safety',
            executable='safety_node',
            name='safety_node',
            output='screen',
            env=_robotaksi_env()
        ),

        # 6. Donanim Arayuzu (Hardware Interface - Motor & Direksiyon Pini Kontrolu)
        Node(
            package='rt_hw_interface',
            executable='hw_gpio_node.py',
            name='hw_gpio_node',
            output='screen',
            env=_robotaksi_env()
        )
    ])
