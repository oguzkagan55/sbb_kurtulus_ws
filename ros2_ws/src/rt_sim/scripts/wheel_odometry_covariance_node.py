#!/usr/bin/env python3
"""wheel_odometry_covariance_node: /rt_sim/wheel_odometry (gz-sim AckermannSteering'in ic
odometrisi, bridge.yaml uzerinden) TAMAMEN SIFIR covariance ile gelir - bu eklentinin
gurultu/covariance yapilandirma secenegi yok. Sifir covariance, robot_localization'a "bu olcumde
sifir belirsizlik var" demek olur ve ekf_local_node'un Kalman kazanci hesabini sayisal olarak
patlatir. Bu dugum sadece covariance enjekte ederek /rt_sim/wheel_odometry_cov'a yeniden
yayinlar; ekf_local.yaml'in odom0'i bu topic'i okur. Degerler yaklasik, saha testiyle
ayarlanmali.
"""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from rt_msgs.msg import VehicleState

_POSE_COVARIANCE = [
    0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.01, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.01, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.01, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.01, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.02,
]
_TWIST_COVARIANCE = [
    0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.01, 0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.01, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.01, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.01, 0.0,
    0.0, 0.0, 0.0, 0.0, 0.0, 0.02,
]


class WheelOdometryCovarianceNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry_covariance_node')
        self.pub = self.create_publisher(Odometry, '/rt_sim/wheel_odometry_cov', 10)
        self.state_pub = self.create_publisher(VehicleState, '/vehicle/state', 10)
        self.create_subscription(Odometry, '/rt_sim/wheel_odometry', self._cb, 10)

    def _cb(self, msg: Odometry) -> None:
        # KRITIK: AckermannSteering eklentisi frame'leri "robotaksi/odom" /
        # "robotaksi/base_footprint" olarak damgalar; bu frame'ler TF agacinda YOK.
        # robot_localization pose'u world_frame'e (odom) donusturemeyince TUM odom0
        # olcumlerini SESSIZCE atar -> ekf_local salt-IMU kalir, ivme gurultusunu cift-integre
        # edip odom cercevesini surekli kaydirir. Standart cozum: tekerlek odometrisi dogrudan
        # odom->base_link cercevesinde etiketlenir.
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.covariance = _POSE_COVARIANCE
        msg.twist.covariance = _TWIST_COVARIANCE
        self.pub.publish(msg)

        # Publish vehicle state for speed_pid_node in simulation. Tum alanlar GERCEK_DONANIM_
        # ENTEGRASYON_PLANI.md M1.1 geregi acikca dolduruluyor, varsayilan sifirlara guvenilmiyor.
        state_msg = VehicleState()
        state_msg.header.stamp = self.get_clock().now().to_msg()
        state_msg.header.frame_id = 'base_link'
        state_msg.speed = msg.twist.twist.linear.x
        # steering_angle joint feedback'ten degil sabit 0'dan geliyor - M2.4'te /joint_states'ten
        # turetilecek (iki on steering joint -> sanal orta Ackermann acisi).
        state_msg.steering_angle = 0.0
        state_msg.brake = 0.0
        state_msg.mode = VehicleState.MODE_AUTONOMOUS
        state_msg.estop_pressed = False
        # Sim'de ayri bir arm handshake yok: backend her zaman hazir/armed kabul edilir.
        state_msg.actuation_ready = True
        state_msg.armed = True
        state_msg.fault_code = 0
        self.state_pub.publish(state_msg)



def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometryCovarianceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
