// Serial Bridge Node — UART bridge between ROS2 and STM32
// Uses custom binary protocol with checksum for reliable communication
// Based on patterns from LeoRover/leocore_firmware_ros2 and common serial bridge impls

#include <rclcpp/rclcpp.hpp>
#include <jetracer/msg/motor_command.hpp>
#include <jetracer/msg/line_sensor.hpp>
#include <jetracer/serial_protocol.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <cstring>
#include <thread>
#include <mutex>
#include <deque>

namespace jetracer {

class SerialBridgeNode : public rclcpp::Node {
public:
  SerialBridgeNode() : Node("serial_bridge_node") {
    this->declare_parameter<std::string>("port", "/dev/ttyTHS1");  // Jetson UART
    this->declare_parameter<int>("baudrate", 115200);
    this->declare_parameter<int>("read_timeout_ms", 50);
    this->declare_parameter<int>("heartbeat_interval_ms", 200);

    // Publishers
    pub_sensor_ = this->create_publisher<jetracer::msg::LineSensor>("/sensor/line", 10);

    // Subscribers
    sub_motor_ = this->create_subscription<jetracer::msg::MotorCommand>(
        "/cmd/motor", 10,
        std::bind(&SerialBridgeNode::onMotorCommand, this, std::placeholders::_1));

    // Open serial port
    if (!openSerial()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to open serial port. Check wiring/permissions.");
      rclcpp::shutdown();
      return;
    }

    // Start reader thread
    reader_running_ = true;
    reader_thread_ = std::thread(&SerialBridgeNode::readerLoop, this);

    int hb_interval = this->get_parameter("heartbeat_interval_ms").as_int();
    hb_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(hb_interval),
        std::bind(&SerialBridgeNode::sendHeartbeat, this));

    RCLCPP_INFO(this->get_logger(), "Serial bridge started on %s @ %d baud",
                this->get_parameter("port").as_string().c_str(),
                this->get_parameter("baudrate").as_int());
  }

  ~SerialBridgeNode() override {
    reader_running_ = false;
    if (reader_thread_.joinable()) reader_thread_.join();
    if (serial_fd_ >= 0) close(serial_fd_);
  }

private:
  bool openSerial() {
    std::string port = this->get_parameter("port").as_string();
    int baudrate = this->get_parameter("baudrate").as_int();

    serial_fd_ = open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (serial_fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "Cannot open %s: %s", port.c_str(), strerror(errno));
      return false;
    }

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(serial_fd_, &tty) != 0) return false;

    // Set baudrate
    speed_t speed = B115200;
    switch (baudrate) {
      case 9600: speed = B9600; break;
      case 57600: speed = B57600; break;
      case 115200: speed = B115200; break;
      case 230400: speed = B230400; break;
      case 460800: speed = B460800; break;
      case 921600: speed = B921600; break;
      default: RCLCPP_WARN(this->get_logger(), "Unsupported baud %d, using 115200", baudrate);
    }

    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // 8N1, raw mode
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;  // No hardware flow control
    tty.c_cflag |= CREAD | CLOCAL;

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHONL | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~(OPOST | ONLCR);

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;  // 100ms timeout

    tcflush(serial_fd_, TCIFLUSH);
    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) return false;

    return true;
  }

  void onMotorCommand(const jetracer::msg::MotorCommand::SharedPtr msg) {
    if (msg->emergency_stop) {
      sendEmergencyStop();
      return;
    }

    serial::MotorPWM pwm;
    pwm.left_pwm = msg->left_pwm;
    pwm.right_pwm = msg->right_pwm;

    auto frame = serial::encodeFrame(serial::Command::MOTOR_PWM,
                                     reinterpret_cast<const uint8_t*>(&pwm),
                                     sizeof(pwm));
    writeSerial(frame);
  }

  void sendEmergencyStop() {
    RCLCPP_WARN(this->get_logger(), "EMERGENCY STOP");
    serial::MotorPWM stop = {0, 0};
    auto frame = serial::encodeFrame(serial::Command::EMERGENCY,
                                     reinterpret_cast<const uint8_t*>(&stop),
                                     sizeof(stop));
    writeSerial(frame);
  }

  void sendHeartbeat() {
    uint8_t dummy = 0;
    auto frame = serial::encodeFrame(serial::Command::HEARTBEAT, &dummy, 1);
    writeSerial(frame);
  }

  void writeSerial(const std::vector<uint8_t>& data) {
    std::lock_guard<std::mutex> lock(write_mutex_);
    ssize_t written = write(serial_fd_, data.data(), data.size());
    if (written < 0) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Serial write error: %s", strerror(errno));
    }
  }

  void readerLoop() {
    uint8_t buf[256];
    while (reader_running_ && rclcpp::ok()) {
      ssize_t n = read(serial_fd_, buf, sizeof(buf));
      if (n > 0) {
        for (ssize_t i = 0; i < n; ++i) {
          serial::Command cmd;
          std::vector<uint8_t> data;
          if (serial::decodeFrame(buf[i], cmd, data)) {
            handleFrame(cmd, data);
          }
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void handleFrame(serial::Command cmd, const std::vector<uint8_t>& data) {
    switch (cmd) {
      case serial::Command::SENSOR_DATA: {
        if (data.size() >= sizeof(serial::SensorData)) {
          auto* sd = reinterpret_cast<const serial::SensorData*>(data.data());
          auto msg = jetracer::msg::LineSensor();
          msg.header.stamp = this->now();
          msg.header.frame_id = "line_sensor_link";
          for (int i = 0; i < 5; ++i) msg.values[i] = sd->gray_values[i];

          // Compute line position (weighted average)
          double weighted_sum = 0.0, total = 0.0;
          for (int i = 0; i < 5; ++i) {
            // Inverted: dark = low value = on line
            double inv = 4095.0 - sd->gray_values[i];
            weighted_sum += inv * (i - 2.0);  // center at 0
            total += inv;
          }
          msg.line_position = (total > 0) ? (weighted_sum / (total * 2.0)) : 0.0;

          // Cross detection: all sensors dark
          msg.is_cross = true;
          for (int i = 0; i < 5; ++i)
            if (sd->gray_values[i] > 500) msg.is_cross = false;

          pub_sensor_->publish(msg);
        }
        break;
      }
      case serial::Command::ENCODER_DATA: {
        // Publish encoder data (could add encoder topic if needed)
        break;
      }
      case serial::Command::HEARTBEAT: {
        // Heartbeat response received — link alive
        break;
      }
      default:
        break;
    }
  }

  int serial_fd_ = -1;
  std::thread reader_thread_;
  std::atomic<bool> reader_running_{false};
  std::mutex write_mutex_;

  rclcpp::Publisher<jetracer::msg::LineSensor>::SharedPtr pub_sensor_;
  rclcpp::Subscription<jetracer::msg::MotorCommand>::SharedPtr sub_motor_;
  rclcpp::TimerBase::SharedPtr hb_timer_;
};

}  // namespace jetracer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<jetracer::SerialBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
