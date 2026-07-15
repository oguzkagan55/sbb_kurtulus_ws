#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleCmd
from std_msgs.msg import Float32
import math

class ObstacleAvoiderNode(Node):
    def __init__(self):
        super().__init__('obstacle_avoider_node')
        
        # Abonelikler
        self.steer_raw_sub = self.create_subscription(
            VehicleCmd, '/control/cmd_steer_raw', self.steer_callback, 10)
        self.obs_dist_sub = self.create_subscription(
            Float32, '/sensor/ums1', self.obs_dist_callback, 10)
        self.obs_angle_sub = self.create_subscription(
            Float32, '/perception/obstacle_angle', self.obs_angle_callback, 10)
            
        # Yayin
        self.steer_pub = self.create_publisher(VehicleCmd, '/control/cmd_steer', 10)
        
        # Durum Degiskenleri
        self.raw_cmd = VehicleCmd()
        self.obs_dist = 999.0
        self.obs_angle = 0.0
        
        # Parametreler
        self.declare_parameter('avoidance_distance', 2.0)  # Kac metreden itibaren slalom baslayacak?
        self.declare_parameter('avoidance_steer_deg', 25.0) # Slalom yaparken direksiyonu kac derece kiracak?
        
        self.get_logger().info('Slalom (Kacinma) Node baslatildi.')
        
    def steer_callback(self, msg):
        self.raw_cmd = msg
        self.process_avoidance()
        
    def obs_dist_callback(self, msg):
        self.obs_dist = msg.data
        
    def obs_angle_callback(self, msg):
        self.obs_angle = msg.data
        
    def process_avoidance(self):
        final_cmd = VehicleCmd()
        final_cmd.speed = self.raw_cmd.speed
        final_cmd.brake = self.raw_cmd.brake
        final_cmd.emergency = self.raw_cmd.emergency
        
        avoid_dist = self.get_parameter('avoidance_distance').value
        avoid_steer = self.get_parameter('avoidance_steer_deg').value
        
        # Eger engel 2 metre ile 0.6 metre arasindaysa kacis manevrasi yap
        # 0.6'nin altindaysa zaten Muxer fren atacak.
        if self.obs_dist < avoid_dist:
            # Slalom!
            # Lidar onumuzdeki aciyi gonderiyor. Aci 0'dan kucukse (negatif) engel SAGA daha yakindir.
            # Aci 0'dan buyukse (pozitif) engel SOLA daha yakindir.
            if self.obs_angle < 0:
                # Engel sagda -> Sola kir
                final_cmd.steering_angle = -avoid_steer
                self.get_logger().info(f'ENGEL SAGDA! SOLA KACILIYOR! Direksiyon: {final_cmd.steering_angle}')
            else:
                # Engel solda -> Saga kir
                final_cmd.steering_angle = avoid_steer
                self.get_logger().info(f'ENGEL SOLDA! SAGA KACILIYOR! Direksiyon: {final_cmd.steering_angle}')
        else:
            # Engel yok -> Serit takibine devam
            final_cmd.steering_angle = self.raw_cmd.steering_angle
            
        # Modifiye edilmis nihai direksiyon komutunu Muxer'a (cmd_steer) gonder
        self.steer_pub.publish(final_cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoiderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
