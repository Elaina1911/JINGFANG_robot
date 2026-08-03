/**
 * @file motor_test_config.h
 * @brief 独立电机测试固件的可调参数。
 */
#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <stdbool.h>

#if defined(MOTOR_TEST_RZ7889)
/** @brief RZ7889 闭环测试的 PID 输出上限为 70%。 */
#define MOTOR_TEST_DUTY                    7000U
/** @brief 第一轮闭环测试目标转速，单位 milli-rpm，即 40 rpm。 */
#define MOTOR_TEST_TARGET_RPM_MILLI       40000
/** @brief 偏弱的轮速 PI 参数，实际增益为字段值除以 10000。 */
#define MOTOR_TEST_PID_KP                   500
#define MOTOR_TEST_PID_KI                    10
#define MOTOR_TEST_PID_KD                     0
/** @brief 轮速反馈超过此年龄即撤销双轮输出，单位 ms。 */
#define MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS  100U
/** @brief 超过 5 rpm 才执行反馈方向一致性检查，避免零速噪声误判。 */
#define MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI 5000
/** @brief 初测机械转速保护阈值，超过 100 rpm 立即停止。 */
#define MOTOR_TEST_PID_OVERSPEED_RPM_MILLI 100000
#else
/** @brief 其他独立电机测试目标使用 50% 占空比。 */
#define MOTOR_TEST_DUTY                    5000U
#define MOTOR_TEST_TARGET_RPM_MILLI           0
#endif
/** @brief 每个方向的运动持续时间，单位 ms。 */
#define MOTOR_TEST_SEGMENT_MS              2000U
/** @brief 各方向之间的 coast 静止时间，单位 ms。 */
#define MOTOR_TEST_SETTLE_MS               1000U
/** @brief DRV1 实际安装方向相反，仅在 RZ7889 动作测试中交换 FI/BI。 */
#if defined(MOTOR_TEST_RZ7889)
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  true
#else
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  false
#endif
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false
/** @brief 编码器计数方向反相配置，通常与对应电机正方向保持一致。 */
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED  false
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED false
/** @brief AB 编码器每机械圈计数：13 极对 × 四倍频。 */
#define MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION    52U
/** @brief 编码器无边沿后归零的超时，单位 ms。 */
#define MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS          1000U
/** @brief 窗口测速至少需要的计数差。 */
#define MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS        2U
/** @brief 编码器诊断串口输出周期，单位 ms。 */
#define MOTOR_TEST_ENCODER_LOG_PERIOD_MS            100U
/** @brief 测试状态机使用的命令安全超时，单位 ms。 */
#define MOTOR_TEST_COMMAND_TIMEOUT_MS       250U

#endif /* MOTOR_TEST_CONFIG_H */
