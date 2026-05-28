cmake_minimum_required(VERSION 3.8)
project(jetracer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# --- Custom Messages ---
set(msg_files
  msg/ImuData.msg
  msg/MotorCommand.msg
  msg/LineSensor.msg
  msg/ObstacleInfo.msg
)

# --- Custom Services ---
set(srv_files
  srv/SetMotorSpeed.srv
  srv/CalibrateImu.srv
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
)

# --- Shared library (PID controller + Serial protocol) ---
add_library(jetracer_common SHARED
  src/pid_controller.cpp
  src/serial_protocol.cpp
)
target_include_directories(jetracer_common PUBLIC
  include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp
)
ament_target_dependencies(jetracer_common rclcpp)
rosidl_target_interfaces(jetracer_common ${PROJECT_NAME} "rosidl_typesupport_cpp")

# --- MPU6050 Node (I2C) ---
add_executable(mpu6050_node src/mpu6050_node.cpp)
target_include_directories(mpu6050_node PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(mpu6050_node rclcpp std_msgs sensor_msgs)
rosidl_target_interfaces(mpu6050_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(mpu6050_node pthread)

# --- Serial Bridge Node (UART to STM32) ---
add_executable(serial_bridge_node src/serial_bridge_node.cpp)
target_include_directories(serial_bridge_node PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(serial_bridge_node rclcpp std_msgs)
rosidl_target_interfaces(serial_bridge_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(serial_bridge_node jetracer_common pthread)

# --- Motor Control Node (PID) ---
add_executable(motor_control_node src/motor_control_node.cpp)
target_include_directories(motor_control_node PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(motor_control_node rclcpp std_msgs geometry_msgs)
rosidl_target_interfaces(motor_control_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(motor_control_node jetracer_common)

# --- Line Tracking Node ---
add_executable(line_tracking_node src/line_tracking_node.cpp)
target_include_directories(line_tracking_node PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(line_tracking_node rclcpp std_msgs sensor_msgs)
rosidl_target_interfaces(line_tracking_node ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(line_tracking_node jetracer_common)

# --- Obstacle Detection Node (Vision) ---
add_executable(obstacle_detection_node src/obstacle_detection_node.cpp)
target_include_directories(obstacle_detection_node PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(obstacle_detection_node rclcpp std_msgs sensor_msgs cv_bridge OpenCV)
rosidl_target_interfaces(obstacle_detection_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

# --- Navigation Node ---
add_executable(navigation_node src/navigation_node.cpp)
target_include_directories(navigation_node PRIVATE include
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp)
ament_target_dependencies(navigation_node rclcpp std_msgs geometry_msgs nav_msgs tf2 tf2_ros)
rosidl_target_interfaces(navigation_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

# --- Install ---
install(TARGETS
  jetracer_common
  mpu6050_node
  serial_bridge_node
  motor_control_node
  line_tracking_node
  obstacle_detection_node
  navigation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_auto_package()
