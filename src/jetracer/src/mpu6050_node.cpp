// MPU6050 ROS2 Node — Adapted from kartheekmedathati/ros2_mpu6050_driver
// I2C interface on NVIDIA Jetson Orin, publishes IMU data at 200Hz

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <jetracer/mpu6050_driver.hpp>
#include <jetracer/msg/imu_data.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
#include <cmath>
#include <sched.h>
#include <pthread.h>

namespace jetracer {

// --- I2C Driver Implementation ---

MPU6050Driver::MPU6050Driver() = default;

MPU6050Driver::~MPU6050Driver() {
  if (fd_ >= 0) close(fd_);
}

bool MPU6050Driver::init(const std::string& i2c_bus, uint8_t i2c_addr) {
  addr_ = i2c_addr;
  fd_ = open(i2c_bus.c_str(), O_RDWR);
  if (fd_ < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("mpu6050"), "Failed to open I2C bus %s", i2c_bus.c_str());
    return false;
  }

  if (ioctl(fd_, I2C_SLAVE, addr_) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("mpu6050"), "Failed to set I2C slave addr 0x%02X", addr_);
    return false;
  }

  // Wake up MPU6050 (clear sleep bit in PWR_MGMT_1)
  writeByte(0x6B, 0x00);

  // Default config: gyro ±1000 deg/s, accel ±8g, DLPF 5 (10Hz accel, 10Hz gyro)
  setGyroRange(2);
  setAccelRange(2);
  setDLPF(5);

  RCLCPP_INFO(rclcpp::get_logger("mpu6050"), "MPU6050 initialized on %s addr 0x%02X",
              i2c_bus.c_str(), addr_);
  return true;
}

bool MPU6050Driver::writeByte(uint8_t reg, uint8_t val) {
  uint8_t buf[2] = {reg, val};
  return write(fd_, buf, 2) == 2;
}

bool MPU6050Driver::readBytes(uint8_t reg, uint8_t* buf, size_t len) {
  if (write(fd_, &reg, 1) != 1) return false;
  return read(fd_, buf, len) == static_cast<ssize_t>(len);
}

bool MPU6050Driver::readData(ImuRawData& data) {
  uint8_t buf[14];
  if (!readBytes(0x3B, buf, 14)) return false;

  data.accel_x = (buf[0] << 8) | buf[1];
  data.accel_y = (buf[2] << 8) | buf[3];
  data.accel_z = (buf[4] << 8) | buf[5];
  data.temp    = (buf[6] << 8) | buf[7];
  data.gyro_x  = (buf[8] << 8) | buf[9];
  data.gyro_y  = (buf[10] << 8) | buf[11];
  data.gyro_z  = (buf[12] << 8) | buf[13];
  return true;
}

bool MPU6050Driver::calibrate(int samples) {
  ImuOffsets new_offsets;
  for (int i = 0; i < samples; ++i) {
    ImuRawData raw;
    if (!readData(raw)) return false;
    new_offsets.gyro_x_offset  += raw.gyro_x;
    new_offsets.gyro_y_offset  += raw.gyro_y;
    new_offsets.gyro_z_offset  += raw.gyro_z;
    new_offsets.accel_x_offset += raw.accel_x;
    new_offsets.accel_y_offset += raw.accel_y;
    new_offsets.accel_z_offset += raw.accel_z;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  new_offsets.gyro_x_offset  /= samples;
  new_offsets.gyro_y_offset  /= samples;
  new_offsets.gyro_z_offset  /= samples;
  new_offsets.accel_x_offset /= samples;
  new_offsets.accel_y_offset /= samples;
  new_offsets.accel_z_offset /= samples;
  // Account for gravity on Z axis
  new_offsets.accel_z_offset -= (16384.0 / accel_scale_);  // 1g in raw units

  offsets_ = new_offsets;
  RCLCPP_INFO(rclcpp::get_logger("mpu6050"), "Calibration complete (gyro offsets: %.2f, %.2f, %.2f)",
              offsets_.gyro_x_offset, offsets_.gyro_y_offset, offsets_.gyro_z_offset);
  return true;
}

void MPU6050Driver::setOffsets(const ImuOffsets& offsets) { offsets_ = offsets; }

void MPU6050Driver::setGyroRange(uint8_t range) {
  writeByte(0x1B, range << 3);
  setScales(range, 0);  // accel range unchanged in setScales
}

void MPU6050Driver::setAccelRange(uint8_t range) {
  writeByte(0x1C, range << 3);
  setScales(0, range);  // gyro range unchanged in setScales
}

void MPU6050Driver::setDLPF(uint8_t bandwidth) {
  writeByte(0x1A, bandwidth & 0x07);
}

void MPU6050Driver::setScales(uint8_t gyro_range, uint8_t accel_range) {
  // Gyro scale: 0=250, 1=500, 2=1000, 3=2000 deg/s
  constexpr double gyro_scales[] = {131.0, 65.5, 32.8, 16.4};
  // Accel scale: 0=2, 1=4, 2=8, 3=16 g
  constexpr double accel_scales[] = {16384.0, 8192.0, 4096.0, 2048.0};
  gyro_scale_ = gyro_scales[gyro_range & 0x03];
  accel_scale_ = accel_scales[accel_range & 0x03];
}

// --- ROS2 Node ---

class MPU6050Node : public rclcpp::Node {
public:
  MPU6050Node() : Node("mpu6050_node") {
    this->declare_parameter<std::string>("i2c_bus", "/dev/i2c-1");
    this->declare_parameter<int>("i2c_addr", 0x68);
    this->declare_parameter<int>("frequency", 200);
    this->declare_parameter<bool>("calibrate_on_start", true);
    this->declare_parameter<int>("gyro_range", 2);   // ±1000 deg/s
    this->declare_parameter<int>("accel_range", 2);  // ±8g
    this->declare_parameter<int>("dlpf", 5);

    // Complementary filter coefficient
    this->declare_parameter<double>("alpha", 0.96);

    pub_imu_ = this->create_publisher<jetracer::msg::ImuData>("/sensor/imu", 10);

    calib_srv_ = this->create_service<jetracer::srv::CalibrateImu>(
        "/imu/calibrate",
        std::bind(&MPU6050Node::onCalibrate, this,
                  std::placeholders::_1, std::placeholders::_2));

    // Initialize I2C driver
    std::string i2c_bus = this->get_parameter("i2c_bus").as_string();
    int i2c_addr = this->get_parameter("i2c_addr").as_int();
    if (!driver_.init(i2c_bus, static_cast<uint8_t>(i2c_addr))) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize MPU6050. Check wiring.");
      rclcpp::shutdown();
      return;
    }

    driver_.setGyroRange(this->get_parameter("gyro_range").as_int());
    driver_.setAccelRange(this->get_parameter("accel_range").as_int());
    driver_.setDLPF(this->get_parameter("dlpf").as_int());

    if (this->get_parameter("calibrate_on_start").as_bool()) {
      RCLCPP_INFO(this->get_logger(), "Starting auto-calibration (keep sensor still)...");
      driver_.calibrate(500);
    }

    // Real-time scheduling (SCHED_FIFO)
    setRealtimePriority();

    int freq = this->get_parameter("frequency").as_int();
    timer_ = this->create_wall_timer(
        std::chrono::microseconds(1000000 / freq),
        std::bind(&MPU6050Node::publishData, this));

    RCLCPP_INFO(this->get_logger(), "MPU6050 node started at %d Hz", freq);
  }

private:
  void setRealtimePriority() {
    struct sched_param param;
    param.sched_priority = 50;  // Medium real-time priority
    if (sched_setscheduler(0, SCHED_FIFO, &param) != 0) {
      RCLCPP_WARN(this->get_logger(), "Could not set SCHED_FIFO (may need root). Error: %s",
                  strerror(errno));
    }
  }

  void publishData() {
    ImuRawData raw;
    if (!driver_.readData(raw)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Failed to read MPU6050 data");
      return;
    }

    // Convert raw to physical units
    double ax = raw.accel_x / 16384.0 * 9.81;  // m/s^2
    double ay = raw.accel_y / 16384.0 * 9.81;
    double az = raw.accel_z / 16384.0 * 9.81;
    double gx = raw.gyro_x / 131.0 * M_PI / 180.0;  // rad/s
    double gy = raw.gyro_y / 131.0 * M_PI / 180.0;
    double gz = raw.gyro_z / 131.0 * M_PI / 180.0;

    // Complementary filter for attitude estimation
    double dt = 1.0 / this->get_parameter("frequency").as_int();
    double alpha = this->get_parameter("alpha").as_double();

    // Accel-based roll/pitch
    double accel_roll  = std::atan2(ay, az);
    double accel_pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));

    roll_  = alpha * (roll_ + gx * dt) + (1.0 - alpha) * accel_roll;
    pitch_ = alpha * (pitch_ + gy * dt) + (1.0 - alpha) * accel_pitch;
    yaw_  += gz * dt;  // Yaw from gyro only (no magnetometer)

    auto msg = jetracer::msg::ImuData();
    msg.header.stamp = this->now();
    msg.header.frame_id = "imu_link";
    msg.accel_x = ax;  msg.accel_y = ay;  msg.accel_z = az;
    msg.gyro_x = gx;   msg.gyro_y = gy;   msg.gyro_z = gz;
    msg.temperature = raw.temp / 340.0 + 36.53;  // °C
    msg.roll = roll_;  msg.pitch = pitch_;  msg.yaw = yaw_;

    pub_imu_->publish(msg);
  }

  void onCalibrate(const std::shared_ptr<jetracer::srv::CalibrateImu::Request>,
                   std::shared_ptr<jetracer::srv::CalibrateImu::Response> response) {
    RCLCPP_INFO(this->get_logger(), "Calibrating IMU...");
    if (driver_.calibrate(500)) {
      response->success = true;
    } else {
      response->success = false;
    }
  }

  MPU6050Driver driver_;
  rclcpp::Publisher<jetracer::msg::ImuData>::SharedPtr pub_imu_;
  rclcpp::Service<jetracer::srv::CalibrateImu>::SharedPtr calib_srv_;
  rclcpp::TimerBase::SharedPtr timer_;

  double roll_ = 0.0, pitch_ = 0.0, yaw_ = 0.0;
};

}  // namespace jetracer

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<jetracer::MPU6050Node>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
