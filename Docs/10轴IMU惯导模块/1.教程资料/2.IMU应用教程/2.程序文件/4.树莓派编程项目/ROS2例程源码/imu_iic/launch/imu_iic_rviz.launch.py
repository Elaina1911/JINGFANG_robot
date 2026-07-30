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
        ('bus_id', '1', 'Linux I2C bus number.'),
        ('address', '0x50', 'IMU I2C address in decimal or hexadecimal form.'),
        ('device_type', '10axis', 'Declared IMU type: 6axis, 9axis, or 10axis.'),
        ('algorithm', '9axis', 'Attitude algorithm: 6axis or 9axis; use 9axis for 9-axis and 10-axis devices.'),

        # 2. Sensor ranges and bandwidths.
        # 传感器量程与带宽。
        ('acc_range', '4G', 'Accelerometer range: 2G, 4G, 8G, or 16G.'),
        ('acc_bandwidth', '48.3Hz', 'Accelerometer bandwidth; 218Hz, 99Hz, 45Hz, and 22Hz are accepted aliases.'),
        ('gyro_range', '1024dps', 'Gyroscope range: 256dps, 512dps, 1024dps, or 2048dps.'),
        ('gyro_bandwidth', '32.6Hz', 'Gyroscope bandwidth; 176Hz, 92Hz, 41Hz, and 20Hz are accepted aliases.'),

        # 3. Communication and configuration verification.
        # 通信与配置校验。
        ('baud_rate', '115200', 'UART baud-rate setting stored in the IMU configuration.'),
        ('return_rate', '100Hz', 'Device return rate from 1Hz to 250Hz.'),
        ('comm_auto_adjust', 'true', 'Adjust invalid baud-rate and return-rate combinations automatically.'),
        ('verify_config', 'false', 'Read back each written configuration value for verification.'),
        ('restore_default_config', 'false', 'Restore runtime defaults before applying launch parameters.'),

        # 4. Automatic report content.
        # 自动上报内容。
        ('report_flags_mode', 'default_by_device', 'Use default_by_device or explicit report flags.'),
        ('report_flags', '0x1F', 'Explicit report mask: attitude 0x01, quaternion 0x02, acc/gyro 0x04, mag 0x08, baro 0x10.'),
        ('report_flags2_mode', 'disabled', 'Use disabled or explicit for the secondary report mask.'),
        ('report_flags2', '0x00', 'Explicit secondary report mask.'),
        ('auto_report', 'true', 'Enable the device automatic report output.'),

        # 5. Calibration and persistent configuration.
        # 校准与配置保存。
        ('gyro_auto_calibration', 'false', 'Enable gyroscope automatic calibration at startup.'),
        ('baro_auto_calibration', 'false', 'Enable barometer automatic calibration when the declared device has a barometer.'),
        ('start_gyro_calibration', 'false', 'Start one manual gyroscope calibration during initialization.'),
        ('start_mag_calibration', 'false', 'Start one manual magnetometer calibration when available.'),
        ('start_baro_zero_calibration', 'false', 'Start one barometer zero calibration when available.'),
        ('save_config', 'false', 'Save the configured values to device flash.'),

        # 6. ROS topics and TF frames.
        # 话题与 TF 坐标系。
        # ROS
        ('publish_topic', '/imu/data_raw', 'sensor_msgs/Imu output topic.'),
        ('frame_id', 'imu_link', 'Frame ID written to IMU messages and used by the URDF model.'),
        ('fixed_frame', 'world', 'Fixed frame used by RViz.'),
        ('publish_tf', 'true', 'Publish the orientation TF transform.'),
        ('tf_parent_frame', 'world', 'Parent frame of the IMU TF transform.'),

        # 7. Read loop, output, and diagnostics.
        # 读取循环、输出与诊断。
        ('device_info_settle_sec', '1.0', 'Delay after opening the device.'),
        ('config_settle_sec', '1.0', 'Delay after writing device configuration.'),
        ('readback_settle_sec', '1.0', 'Delay after reading back configuration.'),
        ('inter_read_sleep_sec', '0.0', 'Optional delay between individual I2C sensor reads.'),
        ('loop_sleep_sec', '0.0', 'Optional sleep at the end of each acquisition loop.'),
        ('publish_rate_limit', '0.0', 'Maximum ROS publish rate; 0 disables the limit.'),
        ('print_data', 'true', 'Print decoded sensor data to the terminal.'),
        ('print_interval_sec', '0.5', 'Minimum interval between terminal data prints.'),
        ('diagnostics', 'true', 'Enable periodic loop and publish timing diagnostics.'),
        ('diagnostic_interval_sec', '2.0', 'Interval between diagnostic log messages.'),
        ('gravity', '9.80665', 'Gravity constant used to convert acceleration from g to m/s^2.'),

        # 8. sensor_msgs/Imu covariance matrices.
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
        PathJoinSubstitution([FindPackageShare('imu_iic'), 'urdf', 'imu_box.urdf.xacro']),
        ' frame_id:=', LaunchConfiguration('frame_id'),
    ])
    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('imu_iic'), 'launch', 'imu_iic.launch.py'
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
            name='imu_iic_rviz',
            output='screen',
            arguments=['-d', PathJoinSubstitution([
                FindPackageShare('imu_iic'), 'rviz', 'imu_iic.rviz'
            ])],
        ),
    ])
