#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rt_msgs.msg import VehicleState, VehicleCmd
import time

class SpeedPidNode(Node):
    def __init__(self):
        super().__init__('speed_pid_node')
        
        # Abonelik: Gercek hiz
        self.subscription = self.create_subscription(
            VehicleState,
            '/vehicle/state',
            self.state_callback,
            10)
            
        # Abonelik: Hedef hiz (Otonom veya karar katmanindan gelen)
        self.target_sub = self.create_subscription(
            VehicleCmd,
            '/control/cmd_speed_target',
            self.target_callback,
            10)
            
        # Yayin: Muxer'a gidecek gaz pedali komutu
        self.cmd_pub = self.create_publisher(VehicleCmd, '/control/cmd_speed', 10)
        
        # Parametreler (P, I, D)
        self.declare_parameter('target_speed', 1.0) # Varsayilan hedef hiz: 1.0 m/s (dinamik degilse)
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)
        use_sim_time = self.get_parameter('use_sim_time').value
        
        # Simülasyonda (kinematik Ackermann eklentisi) 1-adım gecikmeli feedback döngüsü 
        # kararsızlığını (limit cycle oscillation) önlemek için daha düşük kazançlar kullanılır.
        # Gerçek araçta ise fiziksel eylemsizlik ve sürtünmeyi yenmek için kp=3.0 gereklidir.
        default_kp = 0.0 if use_sim_time else 3.0
        default_ki = 0.0 if use_sim_time else 0.5
        default_kd = 0.0 if use_sim_time else 0.05
        default_ff = 1.0 if use_sim_time else 0.0


        self.declare_parameter('kp', default_kp)
        self.declare_parameter('ki', default_ki)
        self.declare_parameter('kd', default_kd)
        self.declare_parameter('feedforward_gain', default_ff)
        
        self.target_speed = self.get_parameter('target_speed').value
        self.kp = self.get_parameter('kp').value
        self.ki = self.get_parameter('ki').value
        self.kd = self.get_parameter('kd').value
        self.feedforward_gain = self.get_parameter('feedforward_gain').value
        
        # PID Degiskenleri
        self.integral = 0.0
        self.prev_error = 0.0
        self.last_time = self.get_clock().now().nanoseconds / 1e9
        self.first_run = True
        
        self.get_logger().info('Speed PID Node (Gaz Pedali) baslatildi. Hedef Hiz: {} m/s | Kp: {}, Ki: {}, Kd: {}, FF: {}'.format(
            self.target_speed, self.kp, self.ki, self.kd, self.feedforward_gain))

    def target_callback(self, msg: VehicleCmd):
        self.get_logger().info(f"Target callback received speed: {msg.speed:.4f}")
        self.target_speed = msg.speed

    def state_callback(self, msg):
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        if self.first_run:
            self.last_time = current_time
            self.first_run = False
            return
            
        dt = current_time - self.last_time
        
        if dt <= 0.0:
            return
            
        error = self.target_speed - msg.speed
        
        # Oransal (P)
        p_out = self.kp * error
        
        # Integral (I) - Windup onleyici sinirlama ile
        self.integral += error * dt
        self.integral = max(-10.0, min(10.0, self.integral)) # Integral Windup siniri
        i_out = self.ki * self.integral
        
        # Turevsel (D)
        derivative = (error - self.prev_error) / dt
        d_out = self.kd * derivative
        
        # Ileri Besleme (FF)
        ff_out = self.feedforward_gain * self.target_speed
        
        # Toplam Guc (PID + FF)
        control_output = ff_out + p_out + i_out + d_out
        
        self.prev_error = error
        self.last_time = current_time
        
        # ROS 2 Mesajina Donusturme. Geri vites hedefin isaretiyle ayirt edilir:
        #   hedef < 0  -> geri vites: negatif hiz komutu aynen gecer (fren yok)
        #   hedef >= 0 -> ileri: pozitif cikti gaz, negatif cikti fren
        cmd = VehicleCmd()
        if self.target_speed < 0.0:
            cmd.speed = max(control_output, -5.0)  # Geri yonde de %100 PWM siniri
            cmd.brake = 0.0
        elif control_output > 0:
            cmd.speed = min(control_output, 5.0) # Maksimum 5.0 hiz komutu (100% PWM)
            cmd.brake = 0.0
        else:
            cmd.speed = 0.0
            cmd.brake = min(-control_output, 1.0) # Maksimum %100 Fren
            
        self.cmd_pub.publish(cmd)
        
        # INFO seviyesinde yazdiriyoruz ki ekranda rahatca gozuksun
        self.get_logger().info(f"Hiz: {msg.speed:.2f} -> Hedef: {self.target_speed:.2f} | Gaz: {cmd.speed:.2f} (P:{p_out:.2f} I:{i_out:.2f} FF:{ff_out:.2f})")

def main(args=None):
    rclpy.init(args=args)
    node = SpeedPidNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

