import os
ws_dir = os.path.expanduser("~/Desktop/robotaksi_yazilim/ros2_ws")
# 1
p = os.path.join(ws_dir, "src/rt_description/urdf/robotaksi.gazebo.xacro")
c = """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <gazebo>
    <plugin filename="gz-sim-ackermann-steering-system" name="gz::sim::systems::AckermannSteering">
      <left_joint>rear_left_wheel_joint</left_joint><right_joint>rear_right_wheel_joint</right_joint>
      <left_steering_joint>front_left_steer_joint</left_steering_joint><right_steering_joint>front_right_steer_joint</right_steering_joint>
      <kingpin_width>1.46</kingpin_width><steering_limit>0.6</steering_limit>
      <wheel_base>1.3</wheel_base><wheel_separation>1.46</wheel_separation><wheel_radius>0.25</wheel_radius>
      <topic>/cmd_vel</topic>
    </plugin>
  </gazebo>
  <gazebo reference="base_link"><material>Gazebo/White</material></gazebo>
  <gazebo reference="laser">
    <sensor type="gpu_lidar" name="rplidar_sensor"><update_rate>15.0</update_rate><topic>scan</topic><ignition_frame_id>laser</ignition_frame_id><lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14</min_angle><max_angle>3.14</max_angle></horizontal></scan><range><min>0.15</min><max>12.0</max><resolution>0.01</resolution></range></lidar><always_on>true</always_on><visualize>true</visualize></sensor>
  </gazebo>
  <gazebo reference="camera_link">
    <sensor type="camera" name="usb_cam_sensor"><update_rate>30.0</update_rate><topic>image_raw</topic><ignition_frame_id>camera_link</ignition_frame_id><camera><horizontal_fov>1.396</horizontal_fov><image><width>1280</width><height>720</height><format>R8G8B8</format></image><clip><near>0.02</near><far>300</far></clip></camera><always_on>true</always_on><visualize>false</visualize></sensor>
  </gazebo>
</robot>
"""
with open(p, "w") as f: f.write(c)
# 2
p2 = os.path.join(ws_dir, "src/rt_description/urdf/robotaksi.urdf.xacro")
with open(p2, "r") as f: c2 = f.read()
with open(p2, "w") as f: f.write(c2.split("<!-- ============================================== -->\n    <!-- ROS2 CONTROL")[0] + "</robot>\n")
# 3
p3 = os.path.join(ws_dir, "src/rt_sim/launch/sim.launch.py")
c3 = """import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro
def generate_launch_description():
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_rt_sim = get_package_share_directory('rt_sim')
    pkg_rt_description = get_package_share_directory('rt_description')
    world_file = os.path.join(pkg_rt_sim, 'worlds', 'track.sdf')
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')), launch_arguments={'gz_args': f'-r {world_file}'}.items())
    xacro_file = os.path.join(pkg_rt_description, 'urdf', 'robotaksi.urdf.xacro')
    doc = xacro.process_file(xacro_file)
    robot_desc = doc.toprettyxml(indent='  ')
    return LaunchDescription([
        gazebo,
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher', output='screen', parameters=[{'robot_description': robot_desc}]),
        Node(package='ros_gz_sim', executable='create', arguments=['-string', doc.toxml(), '-name', 'robotaksi', '-allow_renaming', 'true', '-z', '0.5'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', '/image_raw@sensor_msgs/msg/Image[gz.msgs.Image', '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'], output='screen'),
        Node(package='rt_sim', executable='gazebo_cmd_bridge.py', name='gazebo_cmd_bridge', output='screen')
    ])
"""
with open(p3, "w") as f: f.write(c3)
# 4
p4 = os.path.join(ws_dir, "src/rt_sim/scripts/gazebo_cmd_bridge.py")
c4 = """#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleCmd
from geometry_msgs.msg import Twist
class GazeboCmdBridge(Node):
    def __init__(self):
        super().__init__('gazebo_cmd_bridge')
        self.subscription = self.create_subscription(VehicleCmd, '/cmd', self.cmd_callback, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
    def cmd_callback(self, msg):
        twist = Twist()
        if msg.emergency or msg.brake > 0.5:
            twist.linear.x = 0.0; twist.angular.z = 0.0
        else:
            twist.linear.x = 1.5; twist.angular.z = float(msg.steering_angle)
        self.publisher.publish(twist)
def main(args=None):
    rclpy.init(args=args); node = GazeboCmdBridge(); rclpy.spin(node); node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': main()
"""
with open(p4, "w") as f: f.write(c4)
print("HER SEY DUZELTILDI!")
