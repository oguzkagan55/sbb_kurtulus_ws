#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
import math

class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_node')
        
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            rclpy.qos.qos_profile_sensor_data)

        self.distance_pub = self.create_publisher(Float32, '/sensor/ums1', 10)
        self.angle_pub = self.create_publisher(Float32, '/perception/obstacle_angle', 10)

        # Onumuzdeki taranacak koni acisi (varsayilan 180 derece = ±90 derece on yarim kure).
        self.declare_parameter('cone_angle_deg', 180.0)
        self.declare_parameter('angle_offset_deg', 180.0) # Lidar'in kablo yonunu ters cevirmek icin (180 derece)
        
        cone_angle = self.get_parameter('cone_angle_deg').value
        angle_offset = self.get_parameter('angle_offset_deg').value
        
        self.half_cone_rad = math.radians(cone_angle / 2.0)
        self.offset_rad = math.radians(angle_offset)
        
        self.get_logger().info(f"Lidar Engel Tespiti baslatildi. Önümüzdeki +-{cone_angle/2} derece taranacak.")

    def scan_callback(self, msg):
        min_distance = float('inf')
        min_angle = 0.0

        num_ranges = len(msg.ranges)
        if num_ranges == 0:
            return

        for i in range(num_ranges):
            angle = msg.angle_min + i * msg.angle_increment + self.offset_rad
            # RPLidar'da acilar bazen -pi..+pi araligindan tasar, normalize edilir.
            while angle > math.pi:
                angle -= 2 * math.pi
            while angle < -math.pi:
                angle += 2 * math.pi

            if -self.half_cone_rad <= angle <= self.half_cone_rad:
                distance = msg.ranges[i]
                if math.isfinite(distance) and distance > msg.range_min and distance < msg.range_max:
                    if distance < min_distance:
                        min_distance = distance
                        min_angle = angle

        # Koni icinde hic nesne yoksa mesafeyi maksimum sayi yap
        if math.isinf(min_distance):
            min_distance = 999.0
            min_angle = 0.0

        out_msg = Float32()
        out_msg.data = min_distance
        self.distance_pub.publish(out_msg)

        angle_msg = Float32()
        angle_msg.data = min_angle
        self.angle_pub.publish(angle_msg)
        
        # Test ederken kolay gormek icin log basalim
        if min_distance < 999.0:
            if min_distance < 2.0:
                side = "SAGDA" if min_angle < 0 else "SOLDA"
                self.get_logger().warn(f"DIKKAT! ONUMUZDE ENGEL VAR: {min_distance:.2f} metre! ({side}, Aci: {math.degrees(min_angle):.1f} deg)")
            else:
                self.get_logger().info(f"Yol acik. En yakin cisim: {min_distance:.2f} metre.")
        else:
            self.get_logger().info("Onumuz tamamen temiz.")

def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
