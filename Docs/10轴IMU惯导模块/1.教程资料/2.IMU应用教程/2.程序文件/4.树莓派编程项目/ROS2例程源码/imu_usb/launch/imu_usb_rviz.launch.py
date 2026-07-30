#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _arg(name, default, description):
    return DeclareLaunchArgument(
        name,
        default_value=str(default),
        description=description,
    )


def generate_launch_description():
    arguments = [
        # 1. Connection, device type, and attitude algorithm.
        # 连接、设备类型与姿态算法。
        ('port', '/dev/imu_usb', 'USB serial device path, for example /dev/imu_usb.'),
        ('baudrate', '115200', 'USB serial baud rate used to open the device.'),
        ('device_type', '10axis', 'Declared IMU type: 6axis, 9axis, or 10axis.'),
        ('algorithm', '9axis', 'Attitude algorithm: 6axis or 9axis; use 9axis for 9-axis and 10-axis devices.'),

        # 2. Sensor ranges, bandwidths, and return rate.
        # 传感器量程、带宽与回传速率。
        ('acc_range', '4G', 'Accelerometer range: 2G, 4G, 8G, or 16G.'),
        ('acc_bandwidth', '48.3Hz', 'Accelerometer bandwidth: 23.9Hz, 32.6Hz, 48.3Hz, or 119.9Hz.'),
        ('gyro_range', '1024dps', 'Gyroscope range: 256dps, 512dps, 1024dps, or 2048dps.'),
        ('gyro_bandwidth', '32.6Hz', 'Gyroscope bandwidth: 23.9Hz, 32.6Hz, 48.3Hz, or 119.9Hz.'),
        ('return_rate', '100Hz', 'Device return rate from 1Hz to 250Hz.'),

        # 3. Automatic report content.
        # 自动上报内容。
        ('auto_report', 'true', 'Enable continuous automatic report frames.'),
        ('report_flags_mode', 'default_by_device', 'Use default_by_device or explicit report flags.'),
        ('report_flags', '0x1F', 'Explicit report mask: attitude 0x01, quaternion 0x02, acc/gyro 0x04, mag 0x08, baro 0x10.'),

        # 4. Calibration and persistent configuration.
        # 校准与配置保存。
        ('gyro_auto_calibration', 'false', 'Enable gyroscope automatic calibration at startup.'),
        ('baro_auto_calibration', 'false', 'Enable barometer automatic calibration when the declared device has a barometer.'),
        ('start_gyro_calibration', 'false', 'Start one manual gyroscope calibration during initialization.'),
        ('start_mag_calibration', 'false', 'Start one manual magnetometer calibration when available.'),
        ('start_baro_zero_calibration', 'false', 'Start one barometer zero calibration when available.'),
        ('save_config', 'false', 'Save the configured values to device flash.'),

        # 5. ROS topics and TF frames.
        # 话题与 TF 坐标系。
        # ROS
        ('publish_topic', '/imu/data_raw', 'sensor_msgs/Imu output topic.'),
        ('frame_id', 'imu_link', 'Frame ID written to IMU messages and used by the URDF model.'),
        ('fixed_frame', 'world', 'Fixed frame used by RViz.'),
        ('publish_tf', 'true', 'Publish the orientation TF transform.'),
        ('tf_parent_frame', 'world', 'Parent frame of the IMU TF transform.'),

        # 6. Read loop, initialization, output, and diagnostics.
        # 读取循环、初始化、输出与诊断。
        ('read_timeout_ms', '10', 'Timeout for one serial report read in milliseconds.'),
        ('init_timeout_ms', '3000', 'Maximum time to wait for all expected initial reports in milliseconds.'),
        ('refresh_window_ms', '10', 'Time window used to refresh report caches before each publish.'),
        ('device_info_settle_sec', '1.0', 'Delay after opening the device.'),
        ('config_settle_sec', '1.0', 'Delay after writing device configuration.'),
        ('readback_settle_sec', '1.0', 'Delay after reading back configuration.'),
        ('publish_rate_limit', '0.0', 'Maximum ROS publish rate; 0 disables the limit.'),
        ('print_data', 'true', 'Print decoded sensor data to the terminal.'),
        ('print_interval_sec', '0.5', 'Minimum interval between terminal data prints.'),
        ('loop_sleep_sec', '0.0', 'Optional sleep at the end of each acquisition loop.'),
        ('diagnostics', 'true', 'Enable periodic loop and publish timing diagnostics.'),
        ('diagnostic_interval_sec', '2.0', 'Interval between diagnostic log messages.'),
        ('gravity', '9.80665', 'Gravity constant used to convert acceleration from g to m/s^2.'),

        # 7. sensor_msgs/Imu covariance matrices.
        # 协方差矩阵。
        # sensor_msgs/Imu
        ('orientation_covariance', '[0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]', 'Nine orientation covariance values.'),
        ('angular_velocity_covariance', '[0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]', 'Nine angular velocity covariance values.'),
        ('linear_acceleration_covariance', '[0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.004]', 'Nine linear acceleration covariance values.'),
    ]

    declared = [_arg(name, default, description) for name, default, description in arguments]
    include_args = [(name, LaunchConfiguration(name)) for name, _, _ in arguments]
    robot_description = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([FindPackageShare('imu_usb'), 'urdf', 'imu_box.urdf.xacro']),
        ' frame_id:=', LaunchConfiguration('frame_id'),
    ])
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('imu_usb'), 'launch', 'imu_usb.launch.py'
        ])),
        launch_arguments=include_args,
    )

    return LaunchDescription(declared + [
        base_launch,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='imu_usb_rviz',
            output='screen',
            arguments=['-d', PathJoinSubstitution([
                FindPackageShare('imu_usb'), 'rviz', 'imu_usb.rviz'
            ])],
        ),
    ])
