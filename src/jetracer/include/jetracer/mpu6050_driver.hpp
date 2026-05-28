// Adapted from kartheekmedathati/ros2_mpu6050_driver (49 stars)
// MPU6050 I2C driver using Linux I2C dev interface
#pragma once

#include <cstdint>
#include <string>

namespace jetracer {

struct ImuRawData {
  int16_t accel_x, accel_y, accel_z;
  int16_t gyro_x, gyro_y, gyro_z;
  int16_t temp;
};

struct ImuOffsets {
  double gyro_x_offset = 0.0, gyro_y_offset = 0.0, gyro_z_offset = 0.0;
  double accel_x_offset = 0.0, accel_y_offset = 0.0, accel_z_offset = 0.0;
};

class MPU6050Driver {
public:
  MPU6050Driver();
  ~MPU6050Driver();

  bool init(const std::string& i2c_bus, uint8_t i2c_addr = 0x68);
  bool calibrate(int samples = 500);
  bool readData(ImuRawData& data);
  void setOffsets(const ImuOffsets& offsets);
  void setGyroRange(uint8_t range);   // 0=250, 1=500, 2=1000, 3=2000 deg/s
  void setAccelRange(uint8_t range);  // 0=2, 1=4, 2=8, 3=16 g
  void setDLPF(uint8_t bandwidth);    // 0-6, lower = more filtering

private:
  int fd_ = -1;
  uint8_t addr_;
  ImuOffsets offsets_;
  double gyro_scale_ = 1.0;
  double accel_scale_ = 1.0;

  bool writeByte(uint8_t reg, uint8_t val);
  bool readBytes(uint8_t reg, uint8_t* buf, size_t len);
  void setScales(uint8_t gyro_range, uint8_t accel_range);
};

}  // namespace jetracer
