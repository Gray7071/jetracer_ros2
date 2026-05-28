<p align="center">
  <h1 align="center">🏎️ JetRacer</h1>
  <p align="center">
    <strong>ROS2 Autonomous Off-Road Vehicle — From Silicon to Soil</strong><br/>
    <em>基于ROS2的NVIDIA Jetson自主越野智能车</em>
  </p>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?style=flat-square&logo=ros" />
  <img src="https://img.shields.io/badge/Platform-Jetson%20Orin-green?style=flat-square&logo=nvidia" />
  <img src="https://img.shields.io/badge/Language-C%2B%2B17-blue?style=flat-square" />
  <img src="https://img.shields.io/badge/License-Apache%202.0-yellow?style=flat-square" />
  <img src="https://img.shields.io/badge/RT-SCHED__FIFO-red?style=flat-square" />
</p>

---

## What Is This?

JetRacer is a **production-grade ROS2 autonomous vehicle** that can follow a line track, handle 90° turns, climb stairs, cross grass, pass speed bumps, and avoid barriers — all while running on an NVIDIA Jetson Orin with a STM32 co-processor for low-level motor control.

> **The car sees. The car decides. The car moves.** All sensors fused, all decisions autonomous.

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                     NVIDIA Jetson Orin                       │
│  ┌──────────┐  ┌──────────┐  ┌───────────┐  ┌───────────┐  │
│  │ MPU6050  │  │  Camera  │  │ Line Track│  │ Navigation │  │
│  │  Node    │  │  Node    │  │   Node    │  │   Node     │  │
│  │ (200Hz)  │  │ (30Hz)   │  │  (100Hz)  │  │  (50Hz)    │  │
│  └────┬─────┘  └────┬─────┘  └─────┬─────┘  └─────┬──────┘  │
│       │IMU          │Obstacles     │Cmd Vel          │States  │
│       ▼             ▼              ▼                 ▼        │
│  ┌────────────────────────────────────────────────────────┐  │
│  │                  ROS2 Topic Bus                        │  │
│  │   /sensor/imu  /sensor/obstacle  /cmd_vel  /sensor/line  │
│  └───────────────────────┬────────────────────────────────┘  │
│                          │                                   │
│                   ┌──────▼──────┐                            │
│                   │ Motor Ctrl  │  PID + Diff Drive Kinematics│
│                   │    Node     │                            │
│                   └──────┬──────┘                            │
│                          │ /cmd/motor                        │
│                   ┌──────▼──────┐                            │
│                   │ Serial Node │  UART Bridge                │
│                   └──────┬──────┘                            │
└──────────────────────────┼──────────────────────────────────┘
                           │ UART (115200 bps)
                           │ Binary Protocol + Checksum
┌──────────────────────────▼──────────────────────────────────┐
│                      STM32 (Co-processor)                     │
│  • PWM generation (4-ch motor)  • Gray-scale ADC (5-ch)      │
│  • Encoder pulse counting       • Emergency stop             │
│  • Servo control (optional)                                  │
└─────────────────────────────────────────────────────────────┘
                           │
                   ┌───────▼───────┐
                   │ Motor Driver  │
                   │   + DC Motors │
                   └───────────────┘
```

## Features

| Feature | Description |
|---------|-------------|
| **MPU6050 IMU** | I2C driver with automatic calibration, complementary filter (roll/pitch/yaw), 200Hz publish rate, SCHED_FIFO real-time scheduling |
| **Serial Bridge** | Custom binary protocol with checksum, heartbeat keepalive, UART to STM32 at 115200 bps |
| **PID Motor Control** | Independent left/right wheel PID with anti-windup, differential drive kinematics, tunable via ROS2 params |
| **Line Tracking** | 5-channel grayscale weighted average, PID steering correction, cross intersection detection, line-lost recovery |
| **Obstacle Detection** | OpenCV-based: stairs (horizontal edge pattern), grass (green + texture), speed bumps (shadow analysis), barriers (color + edge density), curbs (corner response) |
| **Navigation** | Finite state machine with 11 states, tilt-based climb detection, obstacle-type routing, automatic behavior switching |

## Nodes & Topics

```
mpu6050_node ──→ /sensor/imu          (ImuData)
camera ────────→ /camera/image_raw    (Image)
                   └──→ obstacle_detection_node ──→ /sensor/obstacle  (ObstacleInfo)
serial_bridge_node ──→ /sensor/line   (LineSensor)
line_tracking_node ──→ /cmd_vel       (Twist)
navigation_node ─────→ /cmd_vel       (Twist)
motor_control_node ──→ /cmd/motor     (MotorCommand)
                   └──→ serial_bridge_node ──→ STM32 (UART)
```

**Services:**
- `/motor/set_speed` — Set linear/angular velocity
- `/imu/calibrate` — Trigger IMU calibration

## Quick Start

### Prerequisites

- Ubuntu 22.04 (JetPack 6.x on Jetson Orin)
- ROS2 Humble
- OpenCV 4.x
- I2C enabled (`/dev/i2c-1`)
- UART enabled (`/dev/ttyTHS1`)

```bash
# Install ROS2 Humble
# https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html

# Install dependencies
sudo apt install -y ros-humble-cv-bridge ros-humble-tf2-ros libi2c-dev

# Enable I2C on Jetson
sudo /opt/nvidia/jetson-io/jetson-io.py  # Configure 40-pin header
```

### Build

```bash
cd ~/ros2_ws/src
git clone https://github.com/utawe/jetracer_ros2.git
cd jetracer_ros2
# Review config/jetracer_params.yaml for your hardware

cd ~/ros2_ws
colcon build --packages-select jetracer --symlink-install
source install/setup.bash
```

### Run

```bash
# Full autonomous mode
ros2 launch jetracer jetracer.launch.py

# With custom camera
ros2 launch jetracer jetracer.launch.py camera_topic:=/my_camera/image_raw

# Individual nodes
ros2 run jetracer mpu6050_node
ros2 run jetracer serial_bridge_node
ros2 run jetracer motor_control_node
ros2 run jetracer line_tracking_node
ros2 run jetracer obstacle_detection_node
ros2 run jetracer navigation_node
```

### Tune PID

```bash
# View current parameters
ros2 param list

# Tune speed PID
ros2 param set /motor_control_node speed_kp 100.0
ros2 param set /motor_control_node speed_ki 15.0

# Tune line tracking
ros2 param set /line_tracking_node line_kp 3.0
ros2 param set /line_tracking_node base_speed 0.5
```

## Serial Protocol (STM32)

```
Frame: [0xA5 0x5A] [LEN] [CMD] [DATA...] [XOR-CHECKSUM]

Commands:
  0x01 MOTOR_PWM    → left_pwm(2B) + right_pwm(2B)  [to STM32]
  0x10 SENSOR_REQ   → empty                           [to STM32]
  0x11 SENSOR_DATA  → 5×gray(2B) + encoders(8B) + batt(2B)  [from STM32]
  0x20 HEARTBEAT    → 0x00                             [bidirectional]
  0xFF EMERGENCY    → 0x00 0x00 0x00 0x00             [to STM32]
```

STM32 side receives PWM commands and generates the corresponding PWM signals to motor drivers. It also reads 5-channel grayscale sensors via ADC and returns data on request.

## Real-time Performance

The MPU6050 node sets `SCHED_FIFO` with priority 50 for deterministic sensor reads:

```cpp
struct sched_param param;
param.sched_priority = 50;
sched_setscheduler(0, SCHED_FIFO, &param);
```

## Project Structure

```
jetracer_ros2/
├── README.md
├── LICENSE
└── src/jetracer/
    ├── CMakeLists.txt
    ├── package.xml
    ├── msg/
    │   ├── ImuData.msg          # IMU with attitude angles
    │   ├── MotorCommand.msg     # PWM duty for left/right
    │   ├── LineSensor.msg       # 5-channel grayscale + position
    │   └── ObstacleInfo.msg     # Type, confidence, distance
    ├── srv/
    │   ├── SetMotorSpeed.srv    # Set velocity
    │   └── CalibrateImu.srv     # Calibrate IMU
    ├── include/jetracer/
    │   ├── mpu6050_driver.hpp   # I2C driver
    │   ├── pid_controller.hpp   # PID with anti-windup
    │   ├── serial_protocol.hpp  # Binary protocol
    │   └── obstacle_detector.hpp # Vision detectors
    ├── src/
    │   ├── mpu6050_node.cpp           # IMU sensor node (200Hz)
    │   ├── serial_bridge_node.cpp     # UART to STM32
    │   ├── motor_control_node.cpp     # PID motor control
    │   ├── line_tracking_node.cpp     # Line following
    │   ├── obstacle_detection_node.cpp # Vision obstacle detection
    │   ├── navigation_node.cpp        # State machine
    │   ├── pid_controller.cpp         # PID implementation
    │   └── serial_protocol.cpp        # Protocol implementation
    ├── launch/
    │   └── jetracer.launch.py    # Full system launch
    └── config/
        └── jetracer_params.yaml  # All tunable parameters
```

## Key Design Decisions

- **Why STM32 co-processor?** Offloading PWM generation and ADC sampling to a dedicated MCU frees the Jetson for vision and decision-making. STM32 provides microsecond-precise motor control that Linux cannot guarantee.
- **Why binary serial protocol?** Text protocols (JSON, ASCII) add latency and parsing overhead. A compact binary frame with checksum is reliable and efficient for the ~200Hz control loop.
- **Why SCHED_FIFO?** The default Linux CFS scheduler can delay IMU reads by 50ms+. SCHED_FIFO guarantees the sensor thread runs within microseconds of its scheduled time.
- **Why complementary filter?** Kalman filters need accurate noise models. For a low-cost MPU6050, a complementary filter (α=0.96) provides stable attitude at a fraction of the computation cost.

## Hardware

| Component | Part |
|-----------|------|
| Main Controller | NVIDIA Jetson Orin (Nano/NX/AGX) |
| Co-processor | STM32F103C8T6 (Blue Pill) |
| IMU | MPU6050 (I2C, 0x68) |
| Camera | USB Camera / CSI camera |
| Grayscale | 5-channel TCRT5000 array |
| Motor Driver | L298N / TB6612 |
| Motors | DC geared motors with encoders |
| Battery | 12V LiPo (step-down to 5V for Jetson) |

## License

Apache 2.0 — see [LICENSE](LICENSE)

---

<p align="center">
  <sub>Built for the track. Built for the rough. Built to win.</sub>
</p>
