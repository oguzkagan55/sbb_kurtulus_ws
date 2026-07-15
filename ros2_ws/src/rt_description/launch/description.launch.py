import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    return env


def generate_launch_description():
    # Paket yolunu bul
    pkg_share = get_package_share_directory('rt_description')

    # URDF dosyasinin yolu
    default_model_path = os.path.join(pkg_share, 'urdf', 'robotaksi.urdf.xacro')

    return LaunchDescription([
        DeclareLaunchArgument(
            name='model',
            default_value=default_model_path,
            description='URDF model dosyasinin mutlak yolu'
        ),

        # robot_state_publisher dugumu: URDF'i okuyup /tf_static uzerinden yayinlar
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': ParameterValue(Command(['xacro ', LaunchConfiguration('model')]), value_type=str)}],
            env=_robotaksi_env()
        )
    ])
