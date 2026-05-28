# 视觉障碍物检测结果
std_msgs/Header header

# 障碍物类型
uint8 OBSTACLE_NONE       = 0
uint8 OBSTACLE_STAIRS     = 1
uint8 OBSTACLE_GRASS      = 2
uint8 OBSTACLE_BUMP       = 3   # 减速带
uint8 OBSTACLE_BARRIER    = 4   # 路障
uint8 OBSTACLE_CURB       = 5   # 直角弯/路沿
uint8 obstacle_type

# 置信度 [0.0, 1.0]
float64 confidence

# 到障碍物的距离 (m)，-1 表示未知
float64 distance

# 障碍物在画面中的位置 [-1.0, 1.0]，0为中心
float64 position_x
float64 position_y

# 障碍物所占画面比例 [0.0, 1.0]
float64 area_ratio
