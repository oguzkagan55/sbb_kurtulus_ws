#include <rclcpp/rclcpp.hpp>
#include <rt_msgs/msg/vehicle_cmd.hpp>
#include <rt_msgs/msg/vehicle_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

class SafetyNode : public rclcpp::Node {
public:
  SafetyNode() : Node("safety_node") {
    // Publisher
    cmd_pub_ = this->create_publisher<rt_msgs::msg::VehicleCmd>("/cmd", 10);
    // NAV2_AUTONOMY_PLAN Feature 3: drivetrain_node'a "senin komutun bu dongude
    // gecersiz kilindi" bildirimi - ikinci bir aktuasyon yolu DEGIL, sadece
    // durum/reset bildirimi. Mevcut ic mux mantigina eklendi, onu degistirmedi.
    override_notify_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "/safety/override_notify", 10);

    // Subscribers
    teleop_sub_ = this->create_subscription<rt_msgs::msg::VehicleCmd>(
        "/teleop/cmd", 10,
        std::bind(&SafetyNode::teleop_callback, this, std::placeholders::_1));

    steer_sub_ = this->create_subscription<rt_msgs::msg::VehicleCmd>(
        "/control/cmd_steer", 10,
        std::bind(&SafetyNode::steer_callback, this, std::placeholders::_1));

    speed_sub_ = this->create_subscription<rt_msgs::msg::VehicleCmd>(
        "/control/cmd_speed", 10,
        std::bind(&SafetyNode::speed_callback, this, std::placeholders::_1));

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/safety/estop", 10,
        std::bind(&SafetyNode::estop_callback, this, std::placeholders::_1));

    mode_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/vehicle/mode", 10,
        std::bind(&SafetyNode::mode_callback, this, std::placeholders::_1));

    ums_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/sensor/ums1", 10,
        std::bind(&SafetyNode::ums_callback, this, std::placeholders::_1));

    // 50 Hz Control Loop Timer (20 ms)
    control_timer_ = this->create_wall_timer(
        20ms, std::bind(&SafetyNode::control_loop, this));

    RCLCPP_INFO(this->get_logger(),
                "Safety Node (Merkezi Muxer) 50Hz donguyle baslatildi.");
  }

private:
  void teleop_callback(const rt_msgs::msg::VehicleCmd::SharedPtr msg) {
    teleop_cmd_ = *msg;
    last_teleop_time_ = this->now();
  }

  void steer_callback(const rt_msgs::msg::VehicleCmd::SharedPtr msg) {
    steer_cmd_ = *msg;
    last_steer_time_ = this->now();
  }

  void speed_callback(const rt_msgs::msg::VehicleCmd::SharedPtr msg) {
    speed_cmd_ = *msg;
    last_speed_time_ = this->now();
  }

  void estop_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    estop_active_ = msg->data;
  }

  void mode_callback(const std_msgs::msg::String::SharedPtr msg) {
    current_mode_ = msg->data;
  }

  void ums_callback(const std_msgs::msg::Float32::SharedPtr msg) {
    ums_distance_ = msg->data;
  }

  void control_loop() {
    rt_msgs::msg::VehicleCmd final_cmd;
    final_cmd.speed = 0.0;
    final_cmd.steering_angle = 0.0;
    final_cmd.brake = 0.0;
    final_cmd.emergency = false;

    auto now = this->now();
    // GERCEK_DONANIM_ENTEGRASYON_PLANI.md M1.1: nihai /cmd header'ini uretici dugumlerin
    // stamp'inden bagimsiz olarak safety_node kendi saatiyle burada yazar.
    final_cmd.header.stamp = now;
    final_cmd.header.frame_id = "base_link";

    // 1. KURAL: ACIL DURUM (ESTOP veya UMS < 0.6m)
    if (estop_active_ || ums_distance_ < 0.6) {
      final_cmd.brake = 1.0;
      final_cmd.emergency = true;
      // Diger her seyi yoksay, sadece dur
      cmd_pub_->publish(final_cmd);

      std_msgs::msg::Bool notify;
      notify.data = true;
      override_notify_pub_->publish(notify);
      return;
    }

    {
      std_msgs::msg::Bool notify;
      notify.data = false;
      override_notify_pub_->publish(notify);
    }

    // 2. KURAL: SURUS MODU
    if (current_mode_ == "MANUAL") {
      // Watchdog: Eger klavyeden yari saniyedir sinyal gelmiyorsa dur
      if ((now - last_teleop_time_).seconds() < 0.5) {
        final_cmd = teleop_cmd_;
      } else {
        final_cmd.brake = 1.0;
      }
    } else if (current_mode_ == "AUTONOMOUS") {
      // Direksiyon Watchdog
      if ((now - last_steer_time_).seconds() < 2.0) {
        final_cmd.steering_angle = steer_cmd_.steering_angle;
      } else {
        final_cmd.brake = 1.0; // Yonlendirme yoksa araci kitle
      }

      // Hiz Watchdog (Hiz PID henuz yazilmadigi icin simdilik sadece aci
      // gecerliyse hizi gecir)
      if ((now - last_speed_time_).seconds() < 2.0) {
        final_cmd.speed = speed_cmd_.speed;
      } else {
        final_cmd.speed =
            0.0; // Hiz PID yoksa durarak direksiyon dondur (Test icin)
      }
    }

    cmd_pub_->publish(final_cmd);
  }

  // Publishers & Subscribers
  rclcpp::Publisher<rt_msgs::msg::VehicleCmd>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr override_notify_pub_;
  rclcpp::Subscription<rt_msgs::msg::VehicleCmd>::SharedPtr teleop_sub_;
  rclcpp::Subscription<rt_msgs::msg::VehicleCmd>::SharedPtr steer_sub_;
  rclcpp::Subscription<rt_msgs::msg::VehicleCmd>::SharedPtr speed_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ums_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  // Variables
  rt_msgs::msg::VehicleCmd teleop_cmd_;
  rt_msgs::msg::VehicleCmd steer_cmd_;
  rt_msgs::msg::VehicleCmd speed_cmd_;

  rclcpp::Time last_teleop_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  rclcpp::Time last_steer_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  rclcpp::Time last_speed_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);

  bool estop_active_ = false;
  std::string current_mode_ = "MANUAL";
  float ums_distance_ = 999.0;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyNode>());
  rclcpp::shutdown();
  return 0;
}
