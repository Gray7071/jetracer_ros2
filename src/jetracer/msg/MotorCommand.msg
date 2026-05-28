# PWM电机控制指令 — 通过串口发送给STM32
std_msgs/Header header

# 左电机PWM占空比 [-1000, 1000]，正值前进，负值后退
int16 left_pwm

# 右电机PWM占空比 [-1000, 1000]
int16 right_pwm

# 急停标志
bool emergency_stop
