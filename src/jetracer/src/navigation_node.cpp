// Navigation Node — Central decision-making state machine
// Orchestrates line tracking and obstacle handling behaviors
// Fuses IMU + grayscale + vision data for autonomous navigation

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <jetracer/msg/imu_data.hpp>
#include <jetracer/msg/line_sensor.hpp>
#include <jetracer/msg/obstacle_info.hpp>
#include <unordered_map>
#include <string>

namespace jetracer {

class NavigationNode : public rclcpp::Node {
public:
  enum class State : uint8_t {
    IDLE          = 0,  // Waiting for start
    LINE_FOLLOW   = 1,  // Following the line
    RIGHT_TURN    = 2,  // Handling 90-degree right turn
    LEFT_TURN     = 3,  // Handling 90-degree left turn
    CROSS         = 4,  // Crossing intersection
    OBSTACLE_RESP = 5,  // Responding to detected obstacle
    STEPS_CLIMB   = 6,  // Climbing stairs
    GRASS_CROSS   = 7,  // Crossing grass section
    BUMP_PASS     = 8,  // Passing speed bump
    BARRIER_AVOID = 9,  // Avoiding barrier
    EMERGENCY     = 10, // Emergency stop
  };

  NavigationNode() : Node("navigation_node") {
    // Configuration
    this->declare_parameter<double>("obstacle_stop_distance", 0.3);   // m
    this->declare_parameter<double>("obstacle_slow_distance", 1.0);   // m
    this->declare_parameter<double>("grass_speed", 0.8);              // m/s
    this->declare_parameter<double>("bump_speed", 0.3);               // m/s
    this->declare_parameter<double>("steps_speed", 0.2);              // m/s
    this->declare_parameter<double>("tilt_threshold", 0.3);           // rad — detect incline
    this->declare_parameter<double>("cross_speed_factor", 0.6);
    this->declare_parameter<int>("cross_duration_ms", 1500);

    // Publishers
    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Subscribers
    sub_imu_ = this->create_subscription<jetracer::msg::ImuData>(
        "/sensor/imu", 10,
        std::bind(&NavigationNode::onImu, this, std::placeholders::_1));

    sub_line_ = this->create_subscription<jetracer::msg::LineSensor>(
        "/sensor/line", 10,
        std::bind(&NavigationNode::onLineSensor, this, std::placeholders::_1));

    sub_obstacle_ = this->create_subscription<jetracer::msg::ObstacleInfo>(
        "/sensor/obstacle", 10,
        std::bind(&NavigationNode::onObstacle, this, std::placeholders::_1));

    // Control loop at 50 Hz
    control_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&NavigationNode::controlLoop, this));

    transition(State::LINE_FOLLOW);

    RCLCPP_INFO(this->get_logger(), "Navigation node started in LINE_FOLLOW mode");
  }

private:
  void transition(State new_state) {
    if (state_ != new_state) {
      state_name_[static_cast<int>(state_)] = stateToString(state_);
      state_enter_time_ = this->now();
      state_ = new_state;
      RCLCPP_INFO(this->get_logger(), "State: %s → %s",
                  state_name_[static_cast<int>(state_)].c_str(),
                  stateToString(new_state).c_str());
    }
  }

  static std::string stateToString(State s) {
    switch (s) {
      case State::IDLE: return "IDLE";
      case State::LINE_FOLLOW: return "LINE_FOLLOW";
      case State::RIGHT_TURN: return "RIGHT_TURN";
      case State::LEFT_TURN: return "LEFT_TURN";
      case State::CROSS: return "CROSS";
      case State::OBSTACLE_RESP: return "OBSTACLE_RESP";
      case State::STEPS_CLIMB: return "STEPS_CLIMB";
      case State::GRASS_CROSS: return "GRASS_CROSS";
      case State::BUMP_PASS: return "BUMP_PASS";
      case State::BARRIER_AVOID: return "BARRIER_AVOID";
      case State::EMERGENCY: return "EMERGENCY";
      default: return "UNKNOWN";
    }
  }

  void onImu(const jetracer::msg::ImuData::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    current_pitch_ = msg->pitch;
    current_roll_ = msg->roll;
  }

  void onLineSensor(const jetracer::msg::LineSensor::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(line_mutex_);
    is_cross_ = msg->is_cross;
    line_pos_ = msg->line_position;
  }

  void onObstacle(const jetracer::msg::ObstacleInfo::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(obs_mutex_);
    last_obstacle_type_ = msg->obstacle_type;
    last_obstacle_distance_ = msg->distance;
    last_obstacle_confidence_ = msg->confidence;
    last_obstacle_time_ = this->now();
  }

  void controlLoop() {
    auto now = this->now();

    // Check IMU for tilt (emergency — rollover prevention)
    double pitch, roll;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      pitch = current_pitch_;
      roll = current_roll_;
    }

    double tilt_threshold = this->get_parameter("tilt_threshold").as_double();
    if (std::abs(roll) > tilt_threshold * 2.0 || std::abs(pitch) > tilt_threshold * 2.5) {
      transition(State::EMERGENCY);
      emergencyStop();
      return;
    }

    // Check for new obstacle
    {
      std::lock_guard<std::mutex> lock(obs_mutex_);
      auto elapsed = (now - last_obstacle_time_).seconds();
      if (elapsed < 0.3 && last_obstacle_confidence_ > 0.5) {
        handleObstacleState(last_obstacle_type_, last_obstacle_distance_);
      }
    }

    // Line sensor updates
    bool cross;
    {
      std::lock_guard<std::mutex> lock(line_mutex_);
      cross = is_cross_;
    }

    // State machine
    switch (state_) {
      case State::LINE_FOLLOW: {
        if (cross) {
          transition(State::CROSS);
        } else if (std::abs(pitch) > tilt_threshold) {
          // Large pitch = going up/down — could be stairs or ramp
          transition(State::STEPS_CLIMB);
        }
        // Default: line_following_node handles /cmd_vel directly
        break;
      }

      case State::CROSS: {
        auto elapsed = (now - state_enter_time_).seconds();
        int cross_dur = this->get_parameter("cross_duration_ms").as_int();
        if (elapsed * 1000 > cross_dur) {
          transition(State::LINE_FOLLOW);
        }
        break;
      }

      case State::OBSTACLE_RESP: {
        auto elapsed = (now - state_enter_time_).seconds();
        if (elapsed > 2.0) {
          transition(State::LINE_FOLLOW);  // Resume after obstacle cleared
        }
        break;
      }

      case State::STEPS_CLIMB: {
        // During climb: full power, focus on stability over speed
        auto cmd = geometry_msgs::msg::Twist();
        cmd.linear.x = this->get_parameter("steps_speed").as_double();
        cmd.angular.z = 0.0;  // Go straight — no steering during climb
        pub_cmd_vel_->publish(cmd);

        // Exit climb when pitch returns to normal
        if (std::abs(pitch) < tilt_threshold * 0.5) {
          transition(State::LINE_FOLLOW);
        }
        break;
      }

      case State::GRASS_CROSS: {
        auto cmd = geometry_msgs::msg::Twist();
        cmd.linear.x = this->get_parameter("grass_speed").as_double();
        cmd.angular.z = 0.0;
        pub_cmd_vel_->publish(cmd);

        auto elapsed = (now - state_enter_time_).seconds();
        if (elapsed > 3.0) {
          transition(State::LINE_FOLLOW);
        }
        break;
      }

      case State::BUMP_PASS: {
        auto cmd = geometry_msgs::msg::Twist();
        cmd.linear.x = this->get_parameter("bump_speed").as_double();
        cmd.angular.z = 0.0;
        pub_cmd_vel_->publish(cmd);

        auto elapsed = (now - state_enter_time_).seconds();
        if (elapsed > 2.0) {
          transition(State::LINE_FOLLOW);
        }
        break;
      }

      case State::BARRIER_AVOID: {
        // Hard turn to avoid barrier
        auto cmd = geometry_msgs::msg::Twist();
        cmd.linear.x = 0.3;
        cmd.angular.z = -2.0;  // Hard right
        pub_cmd_vel_->publish(cmd);

        auto elapsed = (now - state_enter_time_).seconds();
        if (elapsed > 1.5) {
          transition(State::LINE_FOLLOW);
        }
        break;
      }

      case State::EMERGENCY:
      case State::IDLE:
      default:
        emergencyStop();
        break;
    }
  }

  void handleObstacleState(int obstacle_type, double distance) {
    double stop_dist = this->get_parameter("obstacle_stop_distance").as_double();

    switch (obstacle_type) {
      case 1:  // Stairs → climb
        if (distance < stop_dist) transition(State::STEPS_CLIMB);
        break;
      case 2:  // Grass → cross
        if (distance < stop_dist) transition(State::GRASS_CROSS);
        break;
      case 3:  // Speed bump → slow pass
        if (distance < stop_dist) transition(State::BUMP_PASS);
        break;
      case 4:  // Barrier → avoid
        if (distance < stop_dist * 2) transition(State::BARRIER_AVOID);
        break;
      default:
        transition(State::OBSTACLE_RESP);
        break;
    }
  }

  void emergencyStop() {
    auto cmd = geometry_msgs::msg::Twist();
    cmd.linear.x = 0.0;
    cmd.angular.z = 0.0;
    pub_cmd_vel_->publish(cmd);
  }

  State state_ = State::IDLE;
  rclcpp::Time state_enter_time_;
  std::string state_name_[16];

  // Sensor data (thread-safe)
  std::mutex imu_mutex_, line_mutex_, obs_mutex_;
  double current_pitch_ = 0.0, current_roll_ = 0.0;
  bool is_cross_ = false;
  double line_pos_ = 0.0;
  int last_obstacle_type_ = 0;
  double last_obstacle_distance_ = -1.0;
  double last_obstacle_confidence_ = 0.0;
  rclcpp::Time last_obstacle_time_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;
  rclcpp::Subscription<jetracer::msg::ImuData>::SharedPtr sub_imu_;
  rclcpp::Subscription<jetracer::msg::LineSensor>::SharedPtr sub_line_;
  rclcpp::Subscription<jetracer::msg::ObstacleInfo>::SharedPtr sub_obstacle_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace jetracer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<jetracer::NavigationNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
