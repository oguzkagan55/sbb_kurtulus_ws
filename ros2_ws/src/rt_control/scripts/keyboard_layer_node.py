#!/usr/bin/env python3
"""keyboard_layer_node: teleop_keyboard.py'nin yerini alir (NAV2_AUTONOMY_PLAN Feature 3).
Eskisi /cmd'ye dogrudan yayinlayip safety_node'u atlıyordu (teleop-bypass hatasi); bu surum
drivetrain_node'un uc girdisinden biri olarak /control/keyboard_cmd'ye yayinlar, diger tum
kaynaklarla ayni sekilde arabitraja tabi olur. Ayrica 'S' tuşunun geri viteste durup ilerlemedigi
onceki hatayi (rt_hw_interface/teleop_keyboard.py) da cozer: hiz negatife inebilir.
"""
from __future__ import annotations

import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleCmd

_HELP = """
Robotaksi Klavye Denetleyicisi (drivetrain_node uzerinden)
------------------------------------------------------------
        W
   A    S    D

W : Ileri hizi artir
S : Hizi azalt (sifirin altina inip GERI viteste devam eder)
A : Sola don (aciyi artir)
D : Saga don (aciyi azalt)
SPACE : ACIL FREN (hiz ve aci sifirlanir, acil durum aktif)
Q / CTRL-C : Cikis

Not: SystemState MANUAL degilse drivetrain_node bu komutlari yoksayar.
"""


class KeyboardLayerNode(Node):
    def __init__(self):
        super().__init__('keyboard_layer_node')

        self.declare_parameter('max_forward_speed', 5.0)
        self.declare_parameter('max_reverse_speed', -3.0)
        self.declare_parameter('speed_step', 1.0)
        self.declare_parameter('max_steering_angle', 0.5)
        self.declare_parameter('steering_step', 0.1)

        self._pub = self.create_publisher(VehicleCmd, '/control/keyboard_cmd', 10)
        self._speed = 0.0
        self._steering_angle = 0.0
        self._emergency = False

        self.get_logger().info('keyboard_layer_node baslatildi.')

    def _get_key(self) -> str:
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0.1)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)
        return key

    def run(self) -> None:
        print(_HELP)
        self._settings = termios.tcgetattr(sys.stdin)

        max_fwd = self.get_parameter('max_forward_speed').value
        max_rev = self.get_parameter('max_reverse_speed').value
        speed_step = self.get_parameter('speed_step').value
        max_steer = self.get_parameter('max_steering_angle').value
        steer_step = self.get_parameter('steering_step').value

        try:
            while rclpy.ok():
                key = self._get_key()
                if not key:
                    continue

                if key.lower() == 'w':
                    self._speed = min(max_fwd, self._speed + speed_step)
                    self._emergency = False
                elif key.lower() == 's':
                    self._speed = max(max_rev, self._speed - speed_step)
                    self._emergency = False
                elif key.lower() == 'a':
                    self._steering_angle = min(max_steer, self._steering_angle + steer_step)
                    self._emergency = False
                elif key.lower() == 'd':
                    self._steering_angle = max(-max_steer, self._steering_angle - steer_step)
                    self._emergency = False
                elif key == ' ':
                    self._speed = 0.0
                    self._steering_angle = 0.0
                    self._emergency = True
                elif key.lower() == 'q' or key == '\x03':
                    break

                cmd = VehicleCmd()
                cmd.speed = self._speed
                cmd.steering_angle = self._steering_angle
                cmd.brake = 1.0 if self._speed == 0.0 else 0.0
                cmd.emergency = self._emergency
                self._pub.publish(cmd)

                print(f"\rHiz: {self._speed:+.1f} m/s | Yon: {self._steering_angle:.2f} rad | Acil: {self._emergency}", end="")
        except Exception as exc:
            self.get_logger().error(f"Hata olustu: {exc}")
        finally:
            cmd = VehicleCmd()
            cmd.speed = 0.0
            cmd.steering_angle = 0.0
            cmd.emergency = True
            self._pub.publish(cmd)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardLayerNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
