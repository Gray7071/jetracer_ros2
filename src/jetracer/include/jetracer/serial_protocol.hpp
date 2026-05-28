// Binary serial protocol between Jetson (ROS2) and STM32
// Frame: [HEADER(2B)] [LENGTH(1B)] [CMD(1B)] [DATA(NB)] [CHECKSUM(1B)]
#pragma once

#include <cstdint>
#include <vector>

namespace jetracer::serial {

constexpr uint8_t FRAME_HEADER_H = 0xA5;
constexpr uint8_t FRAME_HEADER_L = 0x5A;

enum class Command : uint8_t {
  MOTOR_PWM    = 0x01,  // Set motor PWM duty
  MOTOR_SPEED  = 0x02,  // Set motor speed (PID on STM32 side)
  SERVO_ANGLE  = 0x03,  // Set servo angle (steering)
  SENSOR_REQ   = 0x10,  // Request sensor data
  SENSOR_DATA  = 0x11,  // Sensor data response
  ENCODER_DATA = 0x12,  // Encoder count feedback
  HEARTBEAT    = 0x20,  // Heartbeat / keepalive
  EMERGENCY    = 0xFF,  // Emergency stop
};

// PWM command sent to STM32
struct MotorPWM {
  int16_t left_pwm;   // [-1000, 1000]
  int16_t right_pwm;
} __attribute__((packed));

// Sensor data from STM32
struct SensorData {
  uint16_t gray_values[5];   // 5-channel grayscale [0, 4095]
  int32_t left_encoder;      // Left motor encoder count
  int32_t right_encoder;     // Right motor encoder count
  uint16_t battery_mv;       // Battery voltage (mV)
} __attribute__((packed));

// Encode command into frame
std::vector<uint8_t> encodeFrame(Command cmd, const uint8_t* data, uint8_t len);
// Decode frame from bytes; returns true if a complete frame was decoded
bool decodeFrame(uint8_t byte, Command& cmd, std::vector<uint8_t>& data);

// Simple checksum
constexpr uint8_t checksum(const uint8_t* data, size_t len) {
  uint8_t sum = 0;
  for (size_t i = 0; i < len; ++i) sum ^= data[i];
  return sum;
}

}  // namespace jetracer::serial
