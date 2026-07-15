#!/usr/bin/env python3
"""nav2_translation_node: Nav2 controller_server'in /cmd_vel Twist ciktisini drivetrain_node'un
uc girdisinden biri olarak izole eder. Serit-takip duzeltmesi MPPI kritiginde (LaneKeepingCritic)
yapildigindan bu katman ince bir aktarim - Nav2'ye ozel herhangi bir donusum ileride gerekirse
tek yer burasi olur, drivetrain_node arac-fizigi disinda Nav2 detaylarini bilmez.
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Nav2TranslationNode(Node):
    def __init__(self):
        super().__init__('nav2_translation_node')
        self._pub = self.create_publisher(Twist, '/control/nav2_twist', 10)
        self.create_subscription(Twist, '/control/nav2_cmd_vel', self._cmd_vel_cb, 10)
        self.get_logger().info('nav2_translation_node baslatildi.')

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Nav2TranslationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
