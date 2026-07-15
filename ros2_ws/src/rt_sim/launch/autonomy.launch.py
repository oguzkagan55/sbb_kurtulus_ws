import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

# ROS_DOMAIN_ID=71 zorunlu, her Node'a env= ile acikca gecilir - bkz. AGENTS.md.
ROBOTAKSI_ROS_DOMAIN_ID = '71'


def _robotaksi_env():
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = ROBOTAKSI_ROS_DOMAIN_ID
    return env


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', ROBOTAKSI_ROS_DOMAIN_ID),

        # 1. Perception (Serit Tespiti)
        Node(
            package='rt_perception',
            executable='lane_detector_node.py',
            name='lane_detector',
            output='screen',
            env=_robotaksi_env()
        ),

        # 2. Planning (Pure Pursuit Yanal Kontrol)
        Node(
            package='rt_control',
            executable='pure_pursuit_node.py',
            name='pure_pursuit',
            output='screen',
            env=_robotaksi_env()
        ),

        # 3. Planning (Engel Tespiti ve Hiz Kontrol)
        Node(
            package='rt_planning',
            executable='obstacle_avoider_node.py',
            name='obstacle_avoider',
            output='screen',
            env=_robotaksi_env()
        ),

        # 4. Safety (Muxer ve Acil Durum)
        Node(
            package='rt_safety',
            executable='safety_node',
            name='safety_node',
            output='screen',
            env=_robotaksi_env()
        )
    ])
