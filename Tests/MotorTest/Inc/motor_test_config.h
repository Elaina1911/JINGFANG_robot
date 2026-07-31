/**
 * @file motor_test_config.h
 * @brief 独立电机测试固件的可调参数。
 */
#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <stdbool.h>

#include "stm32h7xx_hal.h"

/** @brief 测试占空比，10000 表示 100%；建议从 500..1000 开始。 */
#define MOTOR_TEST_DUTY                    1000U
/** @brief 每个方向的点动持续时间，单位 ms。 */
#define MOTOR_TEST_SEGMENT_MS              1000U
/** @brief 各方向之间的 coast 静止时间，单位 ms。 */
#define MOTOR_TEST_SETTLE_MS                500U
/** @brief 左右电机逻辑正方向反相配置。 */
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  false
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false
/** @brief 测试状态机使用的命令安全超时，单位 ms。 */
#define MOTOR_TEST_COMMAND_TIMEOUT_MS       250U

/**
 * @brief L298N 左右使能脚，仅在独立 L298N 目标中使用。
 *
 * PC0/PC1 在正式固件中是两路 VL53L0X XSHUT；L298N 测试
 * 不启动 ToF，因此可安全复用。如需换脚，只修改以下板级宏。
 */
#define MOTOR_TEST_L298N_LEFT_ENABLE_GPIO_PORT  GPIOC
#define MOTOR_TEST_L298N_LEFT_ENABLE_GPIO_PIN   GPIO_PIN_0
#define MOTOR_TEST_L298N_LEFT_ENABLE_GPIO_CLOCK() __HAL_RCC_GPIOC_CLK_ENABLE()
#define MOTOR_TEST_L298N_RIGHT_ENABLE_GPIO_PORT GPIOC
#define MOTOR_TEST_L298N_RIGHT_ENABLE_GPIO_PIN  GPIO_PIN_1
#define MOTOR_TEST_L298N_RIGHT_ENABLE_GPIO_CLOCK() __HAL_RCC_GPIOC_CLK_ENABLE()

#endif /* MOTOR_TEST_CONFIG_H */
