#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleCmd
import sys
import termios
import tty
import select

msg = """
Robotaksi Klavye Denetleyicisi
---------------------------
Araci hareket ettirmek icin yon tuslarini kullanin:
        W
   A    S    D

W : Ileri (Hizi 1 m/s artir)
S : Fren / Geri (Hizi 1 m/s azalt)
A : Sola don (Aciyi artir)
D : Saga don (Aciyi azalt)
SPACE : ACIL FREN (Hiz ve aci sifirlanir, acil durum aktif)
Q : Cikis yap

Cikmak icin CTRL-C basabilirsiniz.
"""

class TeleopKeyboardNode(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.publisher_ = self.create_publisher(VehicleCmd, '/cmd', 10)
        self.speed = 0.0
        self.steering_angle = 0.0
        self.emergency = False

        self.get_logger().info('Teleop Keyboard Node baslatildi.')

    def get_key(self):
        tty.setraw(sys.stdin.fileno())
        select.select([sys.stdin], [], [], 0.1)
        key = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key

    def run(self):
        print(msg)
        self.settings = termios.tcgetattr(sys.stdin)
        
        try:
            while rclpy.ok():
                key = self.get_key()
                if key:
                    if key.lower() == 'w':
                        self.speed = min(5.0, self.speed + 1.0)
                        self.emergency = False
                    elif key.lower() == 's':
                        self.speed = max(0.0, self.speed - 1.0)
                        self.emergency = False
                    elif key.lower() == 'a':
                        self.steering_angle = min(0.5, self.steering_angle + 0.1)
                        self.emergency = False
                    elif key.lower() == 'd':
                        self.steering_angle = max(-0.5, self.steering_angle - 0.1)
                        self.emergency = False
                    elif key == ' ':
                        self.speed = 0.0
                        self.steering_angle = 0.0
                        self.emergency = True
                    elif key.lower() == 'q' or key == '\x03': # CTRL+C
                        break
                    
                    cmd_msg = VehicleCmd()
                    cmd_msg.speed = self.speed
                    cmd_msg.steering_angle = self.steering_angle
                    cmd_msg.brake = 1.0 if self.speed == 0.0 else 0.0
                    cmd_msg.emergency = self.emergency
                    self.publisher_.publish(cmd_msg)
                    
                    status = f"Hiz: {self.speed:.1f} m/s | Yon: {self.steering_angle:.2f} rad | Acil: {self.emergency}"
                    print(f"\r{status}", end="")
                    
        except Exception as e:
            self.get_logger().error(f"Hata olustu: {e}")
        finally:
            cmd_msg = VehicleCmd()
            cmd_msg.speed = 0.0
            cmd_msg.steering_angle = 0.0
            cmd_msg.emergency = True
            self.publisher_.publish(cmd_msg)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)

def main(args=None):
    rclpy.init(args=args)
    node = TeleopKeyboardNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
