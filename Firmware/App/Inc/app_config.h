/**
 * @file app_config.h
 * @brief 应用任务周期、串口速率和底盘硬件标定常量。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdbool.h>

#define APP_SYSTEM_PERIOD_MS                    10U
#define APP_COMMAND_TIMEOUT_MS                 250U

/* 新底盘协议最大有效载荷，旧名字保留作兼容别名。 */
#define APP_CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH 64U
#define APP_PROTOCOL_MAX_FRAGMENT_SIZE          APP_CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH

/* 控制/运动学默认参数，按当前实车尺寸落地：轮径 130mm，轮距 300mm。 */
#define APP_WHEEL_DIAMETER_MM                  130U
#define APP_WHEEL_CIRCUMFERENCE_MM             408
#define APP_TRACK_WIDTH_MM                     300
#define APP_WHEEL_SPEED_CONTROLLER_FEEDBACK_TIMEOUT_MS 100U
#define APP_WHEEL_SPEED_CONTROLLER_KP          1000
#define APP_WHEEL_SPEED_CONTROLLER_KI             0
#define APP_WHEEL_SPEED_CONTROLLER_KD             0
#define APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MIN  -10000
#define APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MAX   10000
#define APP_HEADING_HOLD_ENABLED              true
#define APP_HEADING_HOLD_LINEAR_THRESHOLD_MM_PER_S 50
#define APP_HEADING_HOLD_ANGULAR_DEADBAND_MRAD_PER_S 100
#define APP_HEADING_PID_KP                    1000
#define APP_HEADING_PID_KI                       0
#define APP_HEADING_PID_KD                       0
#define APP_HEADING_PID_OUTPUT_MIN            -500
#define APP_HEADING_PID_OUTPUT_MAX             500
#define APP_MAX_LINEAR_MM_PER_S               250
#define APP_MAX_ANGULAR_MRAD_PER_S           1000
#define APP_MAX_LINEAR_ACCEL_MM_PER_S2      25000U
#define APP_MAX_ANGULAR_ACCEL_MRAD_PER_S2   50000U

/**
 * @brief 正式应用自动运动输出门禁。
 *
 * 0 表示仅允许接收/解析速度命令和运行遥测，不接受 ACTIVE、MANUAL 或
 * DOCK_ASSIST 使能请求；完成悬空轮、方向、起转死区、急停和限流测试后，
 * 才能在产品配置中显式改为 1。独立 Tests/MotorTest 不使用此门禁。
 */
#define APP_MOTION_OUTPUT_ENABLED             0U

/* 霍尔和磁编码器二选一。0 = AB 霍尔，1 = MT6701 磁编码。 */
#define APP_USE_MAGNETIC_ENCODER                0U

/* 串口 IMU 与避障。 */
#define APP_IMU_TARGET_BAUDRATE             921600U
#define APP_IMU_FALLBACK_BAUDRATE           115200U
#define APP_IMU_BOOT_PROBE_MS                 300U
#define APP_IMU_RETRY_DELAY_MS              1000U
#define APP_IMU_SAMPLE_TIMEOUT_MS            100U
#define APP_IMU_COMMAND_TIMEOUT_MS            20U
#define APP_IMU_REPORT_FLAGS                  0x1FU
#define APP_IMU_RETURN_RATE_CODE              0x00U

#define APP_OBSTACLE_POLL_PERIOD_MS            10U
#define APP_OBSTACLE_SAMPLE_TIMEOUT_MS        150U
#define APP_OBSTACLE_RECOVERY_INITIAL_DELAY_MS 500U
#define APP_OBSTACLE_RECOVERY_MAX_DELAY_MS   5000U
#define APP_OBSTACLE_FRONT_STOP_DISTANCE_MM    300U
#define APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM 400U
#define APP_OBSTACLE_SIDE_STOP_DISTANCE_MM     200U
#define APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM  300U

/* 串口协议与遥测节拍。 */
#define APP_COMMUNICATION_POLL_MS              10U
#define APP_TELEMETRY_BASE_STATE_PERIOD_MS    100U
#define APP_TELEMETRY_WHEEL_ODOM_PERIOD_MS     20U
#define APP_TELEMETRY_IMU_PERIOD_MS            20U
#define APP_TELEMETRY_TOF_PERIOD_MS            50U

/* AB 霍尔编码器基线。 */
#define APP_ENCODER_POLE_PAIRS                13U
#define APP_ENCODER_COUNTS_PER_REVOLUTION (APP_ENCODER_POLE_PAIRS * 4U)
#define APP_ENCODER_STOP_TIMEOUT_MS          1000U
#define APP_ENCODER_SPEED_WINDOW_MIN_COUNTS     2U

/* Confirm both signs during the first wheel-off-ground board test. */
#define APP_MOTOR_LEFT_DIRECTION_INVERTED false
#define APP_MOTOR_RIGHT_DIRECTION_INVERTED false
#define APP_ENCODER_LEFT_DIRECTION_INVERTED false
#define APP_ENCODER_RIGHT_DIRECTION_INVERTED false

#endif /* APP_CONFIG_H */
