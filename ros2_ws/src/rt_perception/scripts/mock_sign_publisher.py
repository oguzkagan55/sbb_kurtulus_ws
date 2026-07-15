#!/usr/bin/env python3
"""Test-amacli: gercek gorü olmadan rt_decision'in SIGN_DETECT/SIGN_ACTION tepkilerini
sentetik SignCandidate/SignDetection yayinlayarak calistirir (NAV2_AUTONOMY_PLAN Verification
adim 4). nav2_autonomy.launch.py'nin varsayilan dugum kumesinin PARCASI DEGILDIR - elle
`ros2 run rt_perception mock_sign_publisher.py --ros-args -p scenario:=dur` ile calistirilir.
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rt_msgs.msg import SignCandidate, SignDetection

_SCENARIO_SIGN_TYPES = {
    'dur': SignDetection.DUR,
    'park_yeri': SignDetection.PARK_YERI,
    'durak': SignDetection.DURAK,
    'sola_mecburi_yon': SignDetection.SOLA_MECBURI_YON,
    'saga_mecburi_yon': SignDetection.SAGA_MECBURI_YON,
    'pedestrian': SignDetection.PEDESTRIAN,
    'red_light': SignDetection.RED_LIGHT,
}


class MockSignPublisher(Node):
    def __init__(self):
        super().__init__('mock_sign_publisher')

        self.declare_parameter('scenario', 'dur')  # bkz. _SCENARIO_SIGN_TYPES anahtarlari
        self.declare_parameter('candidate_distance', 15.0)
        self.declare_parameter('classify_delay_sec', 3.0)
        self.declare_parameter('classify', True)  # False: hic siniflandirma gelmez (fail-safe testi)
        self.declare_parameter('approach_speed_mps', 2.0)
        self.declare_parameter('publish_rate_hz', 5.0)

        scenario = self.get_parameter('scenario').value
        if scenario not in _SCENARIO_SIGN_TYPES:
            raise ValueError(f"Bilinmeyen scenario '{scenario}'. Gecerli degerler: {list(_SCENARIO_SIGN_TYPES)}")
        self._sign_type = _SCENARIO_SIGN_TYPES[scenario]

        self._candidate_pub = self.create_publisher(SignCandidate, '/perception/sign_candidate', 10)
        self._detection_pub = self.create_publisher(SignDetection, '/perception/sign_classified', 10)

        self._distance = self.get_parameter('candidate_distance').value
        self._elapsed_sec = 0.0
        self._classified = False

        rate = self.get_parameter('publish_rate_hz').value
        self._dt = 1.0 / rate
        self.create_timer(self._dt, self._tick)

        self.get_logger().info(
            f"mock_sign_publisher: senaryo='{scenario}' baslangic mesafesi={self._distance:.1f}m"
        )

    def _tick(self) -> None:
        speed = self.get_parameter('approach_speed_mps').value
        self._distance = max(0.0, self._distance - speed * self._dt)
        self._elapsed_sec += self._dt

        cand = SignCandidate()
        cand.distance = self._distance
        cand.bearing = 0.0
        self._candidate_pub.publish(cand)

        if not self._classified and self.get_parameter('classify').value:
            if self._elapsed_sec >= self.get_parameter('classify_delay_sec').value:
                det = SignDetection()
                det.sign_type = self._sign_type
                det.confidence = 0.95
                det.distance = self._distance
                det.valid = True
                self._detection_pub.publish(det)
                self._classified = True
                self.get_logger().info(f"mock_sign_publisher: sign_type={self._sign_type} yayinlandi.")


def main(args=None):
    rclpy.init(args=args)
    node = MockSignPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
