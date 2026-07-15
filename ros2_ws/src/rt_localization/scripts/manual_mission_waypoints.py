#!/usr/bin/env python3
"""manual_mission_waypoints: /mission/waypoints icin elle (parametre ile) tek seferlik bir
rt_msgs/MissionWaypoints yayinlar. Henuz yazilmamis olan geojson_loader'in (GOREV_LISTESI 4.2,
gercek gorevde GEOJSON dosyasindan noktalari okuyup ayni topic'e ayni mesaj tipiyle yayinlayacak
dugum) yerini tutan bir test/gelistirme araci - decision_node'un START->NAVIGATING gecisini ve
state_navigating'i geojson tooling'i beklemeden test etmeyi saglar.

/decision/system_state ile ayni "bir kere yayinla, sonra gec katilanlar icin de sakla" deseni
kullanir (bkz. decision_node.py _STATE_LATCHED_QOS): TRANSIENT_LOCAL publisher + dugum canli
kaldigi surece, decision_node bu araclan once veya sonra baslamis olsun fark etmeksizin son
mesaji alir. Bu yuzden yayindan sonra da spin ile ayakta kalir (Ctrl+C ile kapatilana kadar).

Kullanim:
  ros2 run rt_localization manual_mission_waypoints.py --ros-args \
      -p waypoints_x:="[5.0, 10.0, 10.0]" -p waypoints_y:="[0.0, 0.0, 5.0]"
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rt_msgs.msg import MissionWaypoints

_LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


class ManualMissionWaypointsNode(Node):
    def __init__(self):
        super().__init__('manual_mission_waypoints')

        self.declare_parameter('waypoints_x', [5.0])
        self.declare_parameter('waypoints_y', [0.0])
        self.declare_parameter('frame_id', 'map')

        xs = list(self.get_parameter('waypoints_x').value)
        ys = list(self.get_parameter('waypoints_y').value)
        frame_id = self.get_parameter('frame_id').value

        if len(xs) != len(ys):
            raise ValueError(f'waypoints_x ({len(xs)}) ve waypoints_y ({len(ys)}) uzunluklari esit degil')
        if len(xs) == 0:
            raise ValueError('en az bir waypoint gerekli')

        pub = self.create_publisher(MissionWaypoints, '/mission/waypoints', _LATCHED_QOS)

        msg = MissionWaypoints()
        for x, y in zip(xs, ys):
            msg.waypoints.append(Point(x=float(x), y=float(y), z=0.0))
        pub.publish(msg)

        self.get_logger().info(
            f"{len(msg.waypoints)} waypoint /mission/waypoints'e yayinlandi (frame={frame_id}): "
            + ', '.join(f'({p.x:.2f}, {p.y:.2f})' for p in msg.waypoints)
        )
        self.get_logger().info('Dugum ayakta kalacak (TRANSIENT_LOCAL gec-katilan aboneler icin) - kapatmak icin Ctrl+C.')


def main(args=None):
    rclpy.init(args=args)
    node = ManualMissionWaypointsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
