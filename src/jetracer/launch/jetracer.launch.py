"""
Launch file for JetRacer — ROS2 autonomous off-road vehicle on NVIDIA Jetson Orin.

Launches all nodes:
- mpu6050_node: IMU sensor driver (I2C)
- serial_bridge_node: UART bridge to STM32
- motor_control_node: PID-based differential drive control
- line_tracking_node: Grayscale line following
- obstacle_detection_node: Vision-based obstacle recognition
- navigation_node: Central state machine for autonomous navigation

Usage:
  ros2 launch jetracer jetracer.launch.py
  ros2 launch jetracer jetracer.launch.py camera_topic:=/my_camera/image_raw
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Declare arguments
    camera_topic_arg = DeclareLaunchArgument(
        'camera_topic', default_value='/camera/image_raw',
        description='Camera image topic for obstacle detection'
    )
    serial_port_arg = DeclareLaunchArgument(
        'serial_port', default_value='/dev/ttyTHS1',
        description='Serial port for STM32 communication'
    )
    i2c_bus_arg = DeclareLaunchArgument(
        'i2c_bus', default_value='/dev/i2c-1',
        description='I2C bus for MPU6050'
    )
    imu_freq_arg = DeclareLaunchArgument(
        'imu_frequency', default_value='200',
        description='MPU6050 publishing frequency (Hz)'
    )
    control_freq_arg = DeclareLaunchArgument(
        'control_frequency', default_value='50',
        description='Motor control loop frequency (Hz)'
    )
    base_speed_arg = DeclareLaunchArgument(
        'base_speed', default_value='0.4',
        description='Default line following speed (m/s)'
    )

    # MPU6050 IMU node
    mpu6050_node = Node(
        package='jetracer',
        executable='mpu6050_node',
        name='mpu6050_node',
        output='screen',
        parameters=[LaunchConfiguration('i2c_bus')],
        remappings=[
            ('/i2c_bus', LaunchConfiguration('i2c_bus')),
        ],
    )

    # Serial bridge to STM32
    serial_bridge_node = Node(
        package='jetracer',
        executable='serial_bridge_node',
        name='serial_bridge_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('serial_port'),
            'baudrate': 115200,
        }],
    )

    # Motor control with PID
    motor_control_node = Node(
        package='jetracer',
        executable='motor_control_node',
        name='motor_control_node',
        output='screen',
        parameters=[{
            'control_frequency': LaunchConfiguration('control_frequency'),
            'speed_kp': 80.0,
            'speed_ki': 10.0,
            'speed_kd': 2.0,
            'steering_kp': 60.0,
            'steering_ki': 5.0,
            'steering_kd': 1.5,
            'wheel_base': 0.18,
            'wheel_radius': 0.032,
            'max_linear_speed': 1.5,
            'max_angular_speed': 4.0,
            'max_pwm': 1000,
            'min_pwm': -1000,
        }],
    )

    # Line tracking node
    line_tracking_node = Node(
        package='jetracer',
        executable='line_tracking_node',
        name='line_tracking_node',
        output='screen',
        parameters=[{
            'base_speed': LaunchConfiguration('base_speed'),
            'max_angular': 3.0,
            'line_kp': 2.5,
            'line_ki': 0.3,
            'line_kd': 1.0,
            'control_frequency': 100,
        }],
    )

    # Obstacle detection node (camera)
    obstacle_detection_node = Node(
        package='jetracer',
        executable='obstacle_detection_node',
        name='obstacle_detection_node',
        output='screen',
        parameters=[{
            'camera_topic': LaunchConfiguration('camera_topic'),
            'confidence_threshold': 0.4,
            'process_every_n_frames': 3,
        }],
    )

    # Navigation state machine
    navigation_node = Node(
        package='jetracer',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{
            'obstacle_stop_distance': 0.3,
            'obstacle_slow_distance': 1.0,
            'grass_speed': 0.8,
            'bump_speed': 0.3,
            'steps_speed': 0.2,
            'tilt_threshold': 0.3,
        }],
    )

    return LaunchDescription([
        camera_topic_arg,
        serial_port_arg,
        i2c_bus_arg,
        imu_freq_arg,
        control_freq_arg,
        base_speed_arg,
        mpu6050_node,
        serial_bridge_node,
        motor_control_node,
        line_tracking_node,
        obstacle_detection_node,
        navigation_node,
    ])
