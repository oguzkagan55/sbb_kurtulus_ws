#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rt_msgs.msg import LaneInfo, VehicleCmd
import math

class PurePursuitNode(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')
        
        self.subscription = self.create_subscription(
            LaneInfo,
            '/perception/lane',
            self.lane_callback,
            10)

        self.cmd_pub = self.create_publisher(VehicleCmd, '/control/cmd_steer_raw', 10)

        self.declare_parameter('wheelbase', 1.3)
        self.declare_parameter('max_steering_angle', 0.6) # Yaklasik 34 derece
        
        self.get_logger().info('Pure Pursuit (Yanal Kontrol) Düğümü baslatildi.')

    def lane_callback(self, msg):
        if not msg.valid:
            return
            
        target_x = float(msg.reference_distance)
        if target_x <= 0.0:
            self.get_logger().warning(
                'LaneInfo reference_distance pozitif değil; direksiyon komutu atlandı.',
                throttle_duration_sec=2.0)
            return
        Lwb = self.get_parameter('wheelbase').value
        max_steer = self.get_parameter('max_steering_angle').value

        # LaneInfo center_offset değerini zaten sabit reference_distance noktasında verir;
        # heading_error'ı yeniden eklemek aynı teğet etkisini iki kez sayar.
        target_y = float(msg.center_offset)
        alpha = math.atan2(target_y, target_x)
        # Bisiklet kinematik modeli ile direksiyon acisi
        steering_angle = math.atan2(
            2.0 * Lwb * math.sin(alpha), math.hypot(target_x, target_y))
        steering_angle = max(-max_steer, min(max_steer, steering_angle))

        cmd = VehicleCmd()
        cmd.steering_angle = steering_angle
        self.cmd_pub.publish(cmd)
        
        self.get_logger().debug(f"Hata Y: {msg.center_offset:.2f}m, Aci Hata: {msg.heading_error:.2f}rad -> Direksiyon: {math.degrees(steering_angle):.1f} derece")

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
