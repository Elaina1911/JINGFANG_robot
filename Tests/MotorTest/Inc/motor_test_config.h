/**
 * @file motor_test_config.h
 * @brief 独立电机测试固件的可调参数。
 */
#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <stdbool.h>

/** @brief 测试占空比，10000 表示 100%；当前实板测试使用 50%。 */
#define MOTOR_TEST_DUTY                    5000U
/** @brief 每个方向的点动持续时间，单位 ms；延长到 5 秒便于实机观察 PWM。 */
#define MOTOR_TEST_SEGMENT_MS              5000U
/** @brief 各方向之间的 coast 静止时间，单位 ms。 */
#define MOTOR_TEST_SETTLE_MS               2500U
/** @brief 左右电机逻辑正方向反相配置。 */
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  false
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
