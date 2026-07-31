/**
 * @file motor_output.h
 * @brief 唯一允许写入非零轮 PWM 的安全输出网关。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化两路 PWM 和方向反相配置。 */
bool MotorOutput_Init(bool left_direction_inverted,
                      bool right_direction_inverted);

/** @brief 通过 RobotState 最终闸门后写入左右有符号占空比。 */
bool MotorOutput_SetDuty(int16_t left_duty,
                         int16_t right_duty,
                         uint32_t now_ms);

/** @brief 周期调用，任何故障/禁止/超时都输出 coast。 */
void MotorOutput_EnforceSafety(uint32_t now_ms);
/** @brief 双轮 coast 停止。 */
void MotorOutput_Coast(void);
/** @brief 双轮 brake 停止。 */
void MotorOutput_Brake(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_OUTPUT_H */
