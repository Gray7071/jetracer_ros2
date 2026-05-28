# MPU6050 九轴IMU数据（6轴硬件 + 3轴姿态解算）
std_msgs/Header header

# 加速度计原始值 (m/s^2)
float64 accel_x
float64 accel_y
float64 accel_z

# 陀螺仪原始值 (rad/s)
float64 gyro_x
float64 gyro_y
float64 gyro_z

# 温度 (°C)
float64 temperature

# 姿态角 — 互补滤波解算结果 (rad)
float64 roll
float64 pitch
float64 yaw
