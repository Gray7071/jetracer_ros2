// Line Tracking Node — Processes grayscale sensor array for line following
// Implements PID-based steering correction and cross-intersection detection

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <jetracer/msg/line_sensor.hpp>
#include <jetracer/pid_controller.hpp>

namespace jetracer {

class LineTrackingNode : public rclcpp::Node {
public:
  LineTrackingNode() : Node("line_tracking_node") {
    this->declare_parameter<double>("base_speed", 0.4);        // m/s
    this->declare_parameter<double>("max_angular", 3.0);       // rad/s
    this->declare_parameter<double>("corner_speed_factor", 0.5); // slow down at corners
    this->declare_parameter<double>("line_kp", 2.5);
    this->declare_parameter<double>("line_ki", 0.3);
    this->declare_parameter<double>("line_kd", 1.0);
    this->declare_parameter<double>("lost_line_timeout", 0.5);  // seconds
    this->declare_parameter<int>("control_frequency", 100);

    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    sub_sensor_ = this->create_subscription<jetracer::msg::LineSensor>(
        "/sensor/line", 10,
        std::bind(&LineTrackingNode::onSensorData, this, std::placeholders::_1));

    // PID for line following steering
    double kp, ki, kd;
    this->get_parameter("line_kp", kp);
    this->get_parameter("line_ki", ki);
    this->get_parameter("line_kd", kd);
    steering_pid_ = PIDController(kp, ki, kd, 1.0, -1.0);
    steering_pid_.setWindupLimit(0.5);

    int freq = this->get_parameter("control_frequency").as_int();
    control_timer_ = this->create_wall_timer(
        std::chrono::microseconds(1000000 / freq),
        std::bind(&LineTrackingNode::controlLoop, this));

    last_line_time_ = this->now();

    RCLCPP_INFO(this->get_logger(), "Line tracking node started at %d Hz", freq);
  }

private:
  void onSensorData(const jetracer::msg::LineSensor::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(sensor_mutex_);

    // Check if any sensor detects the line (value below threshold)
    bool line_detected = false;
    for (int i = 0; i < 5; ++i) {
      if (msg->values[i] < 1000) {  // Dark = on line
        line_detected = true;
        break;
      }
    }

    if (line_detected) {
      last_line_time_ = this->now();
      current_line_pos_ = msg->line_position;  // [-1.0, 1.0], 0 = centered
      is_at_cross_ = msg->is_cross;
    }
    // If line lost, keep last known position for recovery timeout
  }

  void controlLoop() {
    std::lock_guard<std::mutex> lock(sensor_mutex_);

    double dt = 1.0 / this->get_parameter("control_frequency").as_int();
    double base_speed = this->get_parameter("base_speed").as_double();
    double max_angular = this->get_parameter("max_angular").as_double();

    auto now = this->now();
    double time_since_line = (now - last_line_time_).seconds();
    double lost_timeout = this->get_parameter("lost_line_timeout").as_double();

    auto cmd = geometry_msgs::msg::Twist();

    if (time_since_line > lost_timeout) {
      // Line lost — stop and search
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.5;  // Gentle spin to reacquire
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "Line lost! Searching...");
    } else {
      // PID steering correction: target position = 0 (center of sensors)
      double steering = steering_pid_.compute(0.0, current_line_pos_, dt);

      // Slow down at crosses and sharp turns
      double speed_factor = 1.0;
      if (is_at_cross_) {
        speed_factor = this->get_parameter("corner_speed_factor").as_double();
      }
      // Also slow down when steering correction is large (sharp turn)
      speed_factor = std::min(speed_factor, 1.0 - std::abs(steering) * 0.4);

      cmd.linear.x = base_speed * speed_factor;
      cmd.angular.z = std::clamp(steering * max_angular, -max_angular, max_angular);
    }

    pub_cmd_vel_->publish(cmd);
  }

  PIDController steering_pid_;
  double current_line_pos_ = 0.0;
  bool is_at_cross_ = false;
  rclcpp::Time last_line_time_;
  std::mutex sensor_mutex_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Subscription<jetracer::msg::LineSensor>::SharedPtr sub_sensor_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace jetracer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<jetracer::LineTrackingNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
