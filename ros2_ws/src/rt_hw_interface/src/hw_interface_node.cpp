#include <rclcpp/rclcpp.hpp>
#include <rt_msgs/msg/vehicle_cmd.hpp>
#include <rt_msgs/msg/vehicle_state.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <string.h>
#include <sstream>
#include <vector>
#include <string>

using std::placeholders::_1;

class HwInterfaceNode : public rclcpp::Node
{
public:
    HwInterfaceNode() : Node("rt_hw_interface")
    {
        // Parametreler
        this->declare_parameter("serial_port", "/dev/ttyACM0");
        this->declare_parameter("baud_rate", 115200);

        port_name_ = this->get_parameter("serial_port").as_string();
        
        // Publisher & Subscriber
        state_pub_ = this->create_publisher<rt_msgs::msg::VehicleState>("/vehicle/state", 10);
        cmd_sub_ = this->create_subscription<rt_msgs::msg::VehicleCmd>(
            "/cmd", 10, std::bind(&HwInterfaceNode::cmd_callback, this, _1));

        // Seri Portu Ac
        setup_serial();

        // Seri Okuma Timer'i (100Hz = 10ms)
        read_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&HwInterfaceNode::read_serial, this));
            
        RCLCPP_INFO(this->get_logger(), "Donanim Arabirimi Baslatildi. Port: %s", port_name_.c_str());
    }

    ~HwInterfaceNode() {
        if (serial_fd_ != -1) {
            close(serial_fd_);
        }
    }

private:
    std::string port_name_;
    int serial_fd_ = -1;
    std::string serial_buffer_ = "";

    rclcpp::Publisher<rt_msgs::msg::VehicleState>::SharedPtr state_pub_;
    rclcpp::Subscription<rt_msgs::msg::VehicleCmd>::SharedPtr cmd_sub_;
    rclcpp::TimerBase::SharedPtr read_timer_;

    void setup_serial() {
        serial_fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_fd_ == -1) {
            RCLCPP_ERROR(this->get_logger(), "Seri port acilamadi: %s", port_name_.c_str());
            return;
        }

        struct termios options;
        tcgetattr(serial_fd_, &options);
        
        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);

        options.c_cflag |= (CLOCAL | CREAD);
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        options.c_cflag &= ~CRTSCTS;

        options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        options.c_iflag &= ~(IXON | IXOFF | IXANY);
        options.c_iflag &= ~(IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL);
        options.c_oflag &= ~OPOST;

        options.c_cc[VMIN]  = 0;
        options.c_cc[VTIME] = 1;

        tcsetattr(serial_fd_, TCSANOW, &options);
        fcntl(serial_fd_, F_SETFL, FNDELAY);
        
        RCLCPP_INFO(this->get_logger(), "Seri port basariyla yapilandirildi.");
    }

    void cmd_callback(const rt_msgs::msg::VehicleCmd::SharedPtr msg) {
        if (serial_fd_ == -1) return;

        // Format: $CMD,<steering_deg>,<throttle_pct>,<brake_pct>,<estop>*<CK>\n
        char buf[128];
        int estop_val = msg->emergency ? 1 : 0;
        
        // Gecici basit CRC (*00) eklendi
        snprintf(buf, sizeof(buf), "$CMD,%.2f,%.2f,%.2f,%d*00\n",
                 msg->steering_angle, msg->speed, msg->brake, estop_val);

        int n = write(serial_fd_, buf, strlen(buf));
        if (n < 0) {
            RCLCPP_WARN(this->get_logger(), "Seri porta yazma hatasi!");
        }
    }

    void read_serial() {
        if (serial_fd_ == -1) return;

        char buf[256];
        int n = read(serial_fd_, buf, sizeof(buf) - 1);
        if (n > 0) {
            buf[n] = '\0';
            serial_buffer_ += buf;

            // Satir satir isleme
            size_t pos;
            while ((pos = serial_buffer_.find('\n')) != std::string::npos) {
                std::string line = serial_buffer_.substr(0, pos);
                serial_buffer_.erase(0, pos + 1);
                
                parse_line(line);
            }
        }
    }

    void parse_line(const std::string& line) {
        // Beklenen Format: $STA,<steer_meas_deg>,<speed_mps>,<mode>,<estop>*<CK>
        // Ornek: $STA,15.5,2.1,A,0*00
        
        if (line.rfind("$STA,", 0) != 0) return; // baslangic kontrolu

        std::stringstream ss(line);
        std::string item;
        std::vector<std::string> tokens;

        while (std::getline(ss, item, ',')) {
            tokens.push_back(item);
        }

        if (tokens.size() >= 5) {
            auto msg = rt_msgs::msg::VehicleState();
            try {
                msg.steering_angle = std::stof(tokens[1]);
                msg.speed = std::stof(tokens[2]);
                
                std::string mode_str = tokens[3];
                if (mode_str == "A") msg.mode = "AUTO";
                else if (mode_str == "E") msg.mode = "EMERGENCY";
                else msg.mode = "MANUAL";
                
                // estop verisi
                std::string estop_str = tokens[4];
                size_t star_pos = estop_str.find('*');
                if (star_pos != std::string::npos) {
                    estop_str = estop_str.substr(0, star_pos);
                }
                msg.estop_pressed = (std::stoi(estop_str) == 1);

                state_pub_->publish(msg);
            } catch (...) {
                RCLCPP_DEBUG(this->get_logger(), "Hatali seri veri hatti formatlandi: %s", line.c_str());
            }
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HwInterfaceNode>());
    rclcpp::shutdown();
    return 0;
}
