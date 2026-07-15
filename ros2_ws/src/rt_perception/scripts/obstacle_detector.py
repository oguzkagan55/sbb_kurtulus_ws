#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import math

class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10)
        self.estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        
        self.declare_parameter('stop_distance', 2.0)
        self.stop_distance = self.get_parameter('stop_distance').value
        
        self.get_logger().info('Obstacle Detector Node baslatildi.')

    def scan_callback(self, msg):
        # Basit on engel kontrolu (ornegin lidar on 10 derece)
        # msg.ranges icerisinden min mesafeyi bul
        # Simdilik iskelet:
        obstacle_detected = False
        
        if obstacle_detected:
            self.get_logger().warn("Engel algilandi! E-STOP gonderiliyor.")
            estop_msg = Bool()
            estop_msg.data = True
            self.estop_pub.publish(estop_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
