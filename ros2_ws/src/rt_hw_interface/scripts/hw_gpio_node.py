#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleCmd

# Jetson uzerinde GPIO import ederken try-except kullanilir (Simulasyonda veya MacOS'ta cokerse diye)
try:
    import Jetson.GPIO as GPIO
    GPIO_AVAILABLE = True
except ImportError:
    GPIO_AVAILABLE = False
    print("WARNING: Jetson.GPIO kutuphanesi bulunamadi! Sahte (Mock) modda calisiyor.")

# Pin Tanimlamalari (BOARD numaralari - Bunlari donanima gore degistirebiliriz)
PIN_THROTTLE_PWM = 32  # PWM destekli bir pin
PIN_REVERSE = 29       # Dijital cikis
PIN_STEER_RIGHT = 31   # Dijital cikis
PIN_STEER_LEFT = 33    # Dijital cikis
PIN_WAKEUP = 35        # Dijital cikis

class HWGPIONode(Node):
    def __init__(self):
        super().__init__('hw_gpio_node')

        if GPIO_AVAILABLE:
            GPIO.setmode(GPIO.BOARD)
            GPIO.setwarnings(False)

            GPIO.setup(PIN_THROTTLE_PWM, GPIO.OUT)
            GPIO.setup(PIN_REVERSE, GPIO.OUT)
            GPIO.setup(PIN_STEER_RIGHT, GPIO.OUT)
            GPIO.setup(PIN_STEER_LEFT, GPIO.OUT)
            GPIO.setup(PIN_WAKEUP, GPIO.OUT)

            # Baslangicta hepsi LOW, motor uyanik HIGH
            GPIO.output(PIN_REVERSE, GPIO.LOW)
            GPIO.output(PIN_STEER_RIGHT, GPIO.LOW)
            GPIO.output(PIN_STEER_LEFT, GPIO.LOW)
            GPIO.output(PIN_WAKEUP, GPIO.HIGH) # Uyandirma sinyali

            # PWM Kurulumu (Gaz) - 50Hz standart
            try:
                self.throttle_pwm = GPIO.PWM(PIN_THROTTLE_PWM, 50) 
                self.throttle_pwm.start(0) # %0 gaz
                self.pwm_enabled = True
            except Exception as e:
                self.get_logger().error(f"PWM aktif edilemedi (jetson-io.py ile acmaniz gerekebilir): {e}")
                self.pwm_enabled = False
        else:
            self.pwm_enabled = False
            self.get_logger().error("JETSON GPIO YOK! Terminalde sadece komutlari yazdiracagim.")

        self.subscription = self.create_subscription(
            VehicleCmd,
            '/cmd',
            self.cmd_callback,
            10
        )
        self.get_logger().info("Jetson GPIO Hardware Interface baslatildi. Arabayi suremeye hazirim!")

    def cmd_callback(self, msg):
        if msg.emergency:
            self.get_logger().warn("ACIL DURUM! Gaz kesildi, tum donanimlar durduruluyor.")
            if GPIO_AVAILABLE:
                if self.pwm_enabled:
                    self.throttle_pwm.ChangeDutyCycle(0)
                GPIO.output(PIN_REVERSE, GPIO.LOW)
                GPIO.output(PIN_STEER_RIGHT, GPIO.LOW)
                GPIO.output(PIN_STEER_LEFT, GPIO.LOW)
                GPIO.output(PIN_WAKEUP, GPIO.LOW)
            return

        # Normal Otonom Surus

        # 1. Gaz (Throttle) -> %0 ile %100 arasi PWM (0-3.3V)
        # Hız m/s cinsinden (max 5 m/s farz edilerek 20 ile çarpıldı). VehicleCmd.speed isaretli
        # geldiginden PWM buyuklugu abs() ile, yon ise asagida PIN_REVERSE ile ayriliyor.
        duty = max(0.0, min(100.0, abs(float(msg.speed)) * 20.0))

        # 2. Direksiyon
        # Radyan cinsinden geldiği için 0.1 radyan (~5.7 derece) eşik değeri kullanıyoruz
        steer_right = GPIO.HIGH if msg.steering_angle < -0.1 else GPIO.LOW
        steer_left = GPIO.HIGH if msg.steering_angle > 0.1 else GPIO.LOW

        # 3. Geri Vites
        # VehicleCmd.speed negatifse geri vites rolesi HIGH yapilir.
        reverse_signal = GPIO.HIGH if msg.speed < 0.0 else GPIO.LOW

        if GPIO_AVAILABLE:
            GPIO.output(PIN_WAKEUP, GPIO.HIGH)
            if self.pwm_enabled:
                self.throttle_pwm.ChangeDutyCycle(duty)
            GPIO.output(PIN_STEER_RIGHT, steer_right)
            GPIO.output(PIN_STEER_LEFT, steer_left)
            GPIO.output(PIN_REVERSE, reverse_signal)
        else:
            self.get_logger().info(f"[MOCK GPIO] Gaz: %{duty:.1f} | Sag: {steer_right} | Sol: {steer_left} | Uyandirma: HIGH")

    def destroy_node(self):
        if GPIO_AVAILABLE:
            if self.pwm_enabled:
                self.throttle_pwm.stop()
            GPIO.cleanup()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = HWGPIONode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
