#!/usr/bin/env python3
"""drivetrain_node: tekil, arac-ozel arabiter. Uc kaynagi (nav2_translation_node,
keyboard_layer_node, rt_decision'in direct_override/speed_limit ciktilari) SystemState'e gore
arabitre eder, bisiklet-modeli donusumunu ve isaretli hiz->geri vites mantigini burada yapar -
ve kasitli olarak safety_node.cpp'nin zaten dinledigi eski arayuze (/vehicle/mode,
/control/cmd_steer, /control/cmd_speed, /teleop/cmd) yayinlar. safety_node yine de gaza/frene
giden TEK kapi olarak kalir; drivetrain_node ona asla dogrudan gazebo/jetson komutu vermez.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rt_msgs.msg import SystemState, VehicleCmd
from std_msgs.msg import Float32, String

_STATE_LATCHED_QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.RELIABLE,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


class DrivetrainNode(Node):
    def __init__(self):
        super().__init__('drivetrain_node')

        self.declare_parameter('wheelbase', 1.3)
        self.declare_parameter('linear_x_epsilon', 0.05)
        self.declare_parameter('control_rate_hz', 30.0)
        self.declare_parameter('nav2_twist_watchdog_timeout_sec', 0.5)
        self.declare_parameter('override_watchdog_timeout_sec', 0.5)
        self.declare_parameter('speed_limit_watchdog_timeout_sec', 0.5)
        # nav2_only=true: otonom yolda TEK komut kaynagi Nav2'dir - rt_decision'in gorev
        # koreografisi girdileri (direct_override durusları: FINISH/dwell/failsafe, speed_limit
        # kisitlari) YOK SAYILIR. Istisna: emergency=true tasiyan override (EMERGENCY durumu,
        # orn. bayat-odometri watchdog'u) gecer - safety_node'un /safety/estop yolu bu hatayi
        # tek basina yakalayamaz. Duruslar bu modda watchdog zinciriyle gerceklesir: hedef
        # bitince Nav2 susar -> nav2_twist bayatlar -> drivetrain susar -> safety_node frenler.
        self.declare_parameter('nav2_only', False)

        # Baslangicta MANUAL varsayilir: rt_decision henuz ayakta degilse otonom komut uretilmez.
        self._system_state = SystemState.MANUAL

        self._nav2_twist = None
        self._nav2_twist_stamp_sec = None
        self._override_cmd = None
        self._override_stamp_sec = None
        self._speed_limit = None
        self._speed_limit_stamp_sec = None

        self._mode_pub = self.create_publisher(String, '/vehicle/mode', 10)
        self._cmd_steer_pub = self.create_publisher(VehicleCmd, '/control/cmd_steer', 10)
        self._cmd_speed_pub = self.create_publisher(VehicleCmd, '/control/cmd_speed', 10)
        self._teleop_pub = self.create_publisher(VehicleCmd, '/teleop/cmd', 10)

        self.create_subscription(SystemState, '/decision/system_state', self._system_state_cb, _STATE_LATCHED_QOS)
        self.create_subscription(Twist, '/control/nav2_twist', self._nav2_twist_cb, 10)
        self.create_subscription(VehicleCmd, '/control/keyboard_cmd', self._keyboard_cb, 10)
        self.create_subscription(VehicleCmd, '/decision/direct_override', self._override_cb, 10)
        self.create_subscription(Float32, '/decision/speed_limit', self._speed_limit_cb, 10)

        rate = self.get_parameter('control_rate_hz').value
        self.create_timer(1.0 / rate, self._control_loop)

        self.get_logger().info('drivetrain_node baslatildi (varsayilan mod: MANUAL).')

    # --- abonelik geri cagirimlari ---------------------------------------------------------

    def _system_state_cb(self, msg: SystemState) -> None:
        self._system_state = msg.state
        mode = String()
        mode.data = 'MANUAL' if msg.state == SystemState.MANUAL else 'AUTONOMOUS'
        self._mode_pub.publish(mode)

    def _nav2_twist_cb(self, msg: Twist) -> None:
        self._nav2_twist = msg
        self._nav2_twist_stamp_sec = self._now_sec()

    def _keyboard_cb(self, msg: VehicleCmd) -> None:
        # Dogrudan, olay-tabanli aktarim (zamanlayici degil): operator tus birakinca yayin da
        # duruyor, boylece safety_node.cpp'nin mevcut /teleop/cmd 0.5s watchdog'u degismeden
        # calismaya devam ediyor (surekli yeniden yayinlarsak bu guvenlik ozelligi kaybolurdu).
        if self._system_state == SystemState.MANUAL:
            self._teleop_pub.publish(msg)

    def _override_cb(self, msg: VehicleCmd) -> None:
        self._override_cmd = msg
        self._override_stamp_sec = self._now_sec()

    def _speed_limit_cb(self, msg: Float32) -> None:
        self._speed_limit = msg.data
        self._speed_limit_stamp_sec = self._now_sec()

    # --- kontrol dongusu (sadece otonom yol: /control/cmd_steer + /control/cmd_speed) --------

    def _control_loop(self) -> None:
        if self._system_state == SystemState.MANUAL:
            return  # /teleop/cmd zaten _keyboard_cb'de olay-tabanli yayinlaniyor

        now = self._now_sec()
        nav2_only = self.get_parameter('nav2_only').value
        override = self._fresh(self._override_cmd, self._override_stamp_sec, 'override_watchdog_timeout_sec', now)
        if override is not None and nav2_only and not override.emergency:
            override = None  # nav2_only: emergency olmayan karar-katmani override'lari devre disi
        if override is not None:
            steering_angle = override.steering_angle
            speed = 0.0 if override.brake >= 1.0 else override.speed
        else:
            twist = self._fresh(self._nav2_twist, self._nav2_twist_stamp_sec, 'nav2_twist_watchdog_timeout_sec', now)
            if twist is None:
                return  # ne override ne taze Nav2 komutu var - safety_node kendi watchdog'uyla durur
            steering_angle, speed = self._bicycle_model(twist)

            if not nav2_only:
                limit = self._fresh(self._speed_limit, self._speed_limit_stamp_sec, 'speed_limit_watchdog_timeout_sec', now)
                if limit is not None and speed > limit:
                    speed = limit

        steer_cmd = VehicleCmd()
        steer_cmd.steering_angle = steering_angle
        self._cmd_steer_pub.publish(steer_cmd)

        speed_cmd = VehicleCmd()
        speed_cmd.speed = speed
        self._cmd_speed_pub.publish(speed_cmd)

    def _bicycle_model(self, twist: Twist) -> tuple[float, float]:
        wheelbase = self.get_parameter('wheelbase').value
        eps = self.get_parameter('linear_x_epsilon').value
        linear_x = twist.linear.x
        # Payda ISARETLI olmali: geri viteste ayni yaw-rate icin direksiyon TERS yonde kirilir
        # (steer = atan(wb*wz/vx), vx<0). Epsilon koruma isaret korunarak uygulanir.
        denom = math.copysign(max(abs(linear_x), eps), linear_x if linear_x != 0.0 else 1.0)
        steering_angle = math.atan(wheelbase * twist.angular.z / denom)
        return steering_angle, linear_x

    def _fresh(self, value, stamp_sec, timeout_param: str, now: float):
        if value is None or stamp_sec is None:
            return None
        timeout = self.get_parameter(timeout_param).value
        if now - stamp_sec > timeout:
            return None
        return value

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = DrivetrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
