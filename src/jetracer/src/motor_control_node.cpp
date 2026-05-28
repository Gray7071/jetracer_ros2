// Motor Control Node — PID-based differential drive motor control
// Adapted from fzoric8/ros2-pid and yashbhaskar/differential_drive_pid_controller
// Converts /cmd_vel (Twist) to PWM commands via PID

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <jetracer/msg/motor_command.hpp>
#include <jetracer/msg/imu_data.hpp>
#include <jetracer/srv/set_motor_speed.hpp>
#include <jetracer/pid_controller.hpp>
#include <chrono>

namespace jetracer {

class MotorControlNode : public rclcpp::Node {
public:
  MotorControlNode() : Node("motor_control_node") {
    // PID parameters
    this->declare_parameter<double>("speed_kp", 80.0);
    this->declare_parameter<double>("speed_ki", 10.0);
    this->declare_parameter<double>("speed_kd", 2.0);
    this->declare_parameter<double>("steering_kp", 60.0);
    this->declare_parameter<double>("steering_ki", 5.0);
    this->declare_parameter<double>("steering_kd", 1.5);
    this->declare_parameter<int>("max_pwm", 1000);
    this->declare_parameter<int>("min_pwm", -1000);
    this->declare_parameter<double>("wheel_base", 0.18);  // m
    this->declare_parameter<double>("wheel_radius", 0.032);  // m
    this->declare_parameter<double>("max_linear_speed", 1.5);  // m/s
    this->declare_parameter<double>("max_angular_speed", 4.0);  // rad/s
    this->declare_parameter<int>("control_frequency", 50);

    initPID();

    pub_motor_ = this->create_publisher<jetracer::msg::MotorCommand>("/cmd/motor", 10);

    sub_cmd_vel_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10,
        std::bind(&MotorControlNode::onCmdVel, this, std::placeholders::_1));

    speed_srv_ = this->create_service<jetracer::srv::SetMotorSpeed>(
        "/motor/set_speed",
        std::bind(&MotorControlNode::onSetSpeed, this,
                  std::placeholders::_1, std::placeholders::_2));

    int freq = this->get_parameter("control_frequency").as_int();
    control_timer_ = this->create_wall_timer(
        std::chrono::microseconds(1000000 / freq),
        std::bind(&MotorControlNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "Motor control node started at %d Hz", freq);
  }

private:
  void initPID() {
    int max_pwm = this->get_parameter("max_pwm").as_int();
    int min_pwm = this->get_parameter("min_pwm").as_int();

    double skp, ski, skd, tkp, tki, tkd;
    this->get_parameter("speed_kp", skp);
    this->get_parameter("speed_ki", ski);
    this->get_parameter("speed_kd", skd);
    this->get_parameter("steering_kp", tkp);
    this->get_parameter("steering_ki", tki);
    this->get_parameter("steering_kd", tkd);

    left_pid_ = PIDController(skp, ski, skd, max_pwm, min_pwm);
    right_pid_ = PIDController(skp, ski, skd, max_pwm, min_pwm);

    // Anti-windup limit: 30% of max output
    left_pid_.setWindupLimit(max_pwm * 0.3);
    right_pid_.setWindupLimit(max_pwm * 0.3);
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    target_linear_ = std::clamp(msg->linear.x,
                                -this->get_parameter("max_linear_speed").as_double(),
                                this->get_parameter("max_linear_speed").as_double());
    target_angular_ = std::clamp(msg->angular.z,
                                 -this->get_parameter("max_angular_speed").as_double(),
                                 this->get_parameter("max_angular_speed").as_double());
  }

  void onSetSpeed(const std::shared_ptr<jetracer::srv::SetMotorSpeed::Request> req,
                  std::shared_ptr<jetracer::srv::SetMotorSpeed::Response> res) {
    target_linear_ = req->linear_x;
    target_angular_ = req->angular_z;
    res->success = true;
    res->message = "Speed set";
  }

  void controlLoop() {
    double linear, angular;
    {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      linear = target_linear_;
      angular = target_angular_;
    }

    // Differential drive kinematics: convert linear/angular to wheel speeds
    double wheel_base = this->get_parameter("wheel_base").as_double();
    double wheel_radius = this->get_parameter("wheel_radius").as_double();

    // Target wheel speeds (rad/s)
    double v_right = (linear + angular * wheel_base / 2.0) / wheel_radius;
    double v_left  = (linear - angular * wheel_base / 2.0) / wheel_radius;

    // Actual wheel speeds would come from encoders; for now use last command as proxy
    // In production: subscribe to encoder data and use that as measurement
    double dt = 1.0 / this->get_parameter("control_frequency").as_int();

    // PID control for each wheel
    double left_pwm = left_pid_.compute(v_left, current_left_speed_, dt);
    double right_pwm = right_pid_.compute(v_right, current_right_speed_, dt);

    // Update estimated speeds for next iteration (open-loop until encoder feedback)
    current_left_speed_ = v_left;
    current_right_speed_ = v_right;

    auto msg = jetracer::msg::MotorCommand();
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    msg.left_pwm = static_cast<int16_t>(left_pwm);
    msg.right_pwm = static_cast<int16_t>(right_pwm);
    msg.emergency_stop = false;

    pub_motor_->publish(msg);
  }

  PIDController left_pid_, right_pid_;
  double target_linear_ = 0.0, target_angular_ = 0.0;
  double current_left_speed_ = 0.0, current_right_speed_ = 0.0;
  std::mutex cmd_mutex_;

  rclcpp::Publisher<jetracer::msg::MotorCommand>::SharedPtr pub_motor_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_;
  rclcpp::Service<jetracer::srv::SetMotorSpeed>::SharedPtr speed_srv_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace jetracer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<jetracer::MotorControlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
