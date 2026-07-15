#!/usr/bin/env python3
"""gazebo_cmd_bridge: /cmd (rt_msgs/VehicleCmd, safety_node'un muzlenmis nihai ciktisi) -> /cmd_vel
(geometry_msgs/Twist, Gazebo'nun gz-sim-ackermann-steering-system eklentisinin girdisi).

Gazebo'nun AckermannSteering eklentisi /cmd_vel.angular.z'yi bir YAW RATE (rad/s) komutu olarak
yorumlar ve kendi ic bisiklet-modeliyle asil direksiyon acisini KENDISI hesaplar - bu yuzden
VehicleCmd.steering_angle (gercek bir tekerlek acisi) buraya dogrudan degil,
drivetrain_node._bicycle_model'in TERSI uygulanarak yazilir.
"""
import math

import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleCmd
from geometry_msgs.msg import Twist


class GazeboCmdBridge(Node):
    def __init__(self):
        super().__init__('gazebo_cmd_bridge')
        self.declare_parameter('wheelbase', 1.3)
        self.subscription = self.create_subscription(VehicleCmd, '/cmd', self.cmd_callback, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

    def cmd_callback(self, msg):
        twist = Twist()
        if msg.emergency or msg.brake > 0.5:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
        else:
            wheelbase = self.get_parameter('wheelbase').value
            speed = float(msg.speed)
            # drivetrain_node._bicycle_model'in tersi: steering_angle = atan(wheelbase*yaw_rate/speed)
            # -> yaw_rate = speed*tan(steering_angle)/wheelbase. steering_angle URDF/nav2_params'ta
            # +-0.6 rad ile sinirli oldugundan tan() burada patlamaz.
            yaw_rate = speed * math.tan(float(msg.steering_angle)) / wheelbase
            twist.linear.x = speed
            twist.angular.z = yaw_rate
        self.publisher.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboCmdBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
