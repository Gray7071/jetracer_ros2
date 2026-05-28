# 灰度传感器阵列数据 — 5路灰度
std_msgs/Header header

# 5路灰度传感器值 [0, 4095]，数值越小越黑（线）
int16[5] values

# 计算出的线位置 [-1.0, 1.0]，0为中心
float64 line_position

# 是否检测到十字路口
bool is_cross
