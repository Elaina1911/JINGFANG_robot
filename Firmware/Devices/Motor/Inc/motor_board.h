/**
 * @file motor_board.h
 * @brief 两路定时器 PWM 与 RZ7889 FI/BI 输入的板级绑定接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef MOTOR_BOARD_H
#define MOTOR_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "rz7889.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 两路电机板级方向配置。
 *
 * 反相只改变逻辑正方向，不改变 RZ7889 的 FI/BI 互斥和停止语义。
 */
typedef struct
{
  /** 左轮逻辑正方向是否交换 FI/BI。 */
  bool left_direction_inverted;
  /** 右轮逻辑正方向是否交换 FI/BI。 */
  bool right_direction_inverted;
} MotorBoardConfig;

/*
 * Board mapping from the current schematic:
 *   left / DRV1: FI=PA7 TIM3_CH2, BI=PA6 TIM3_CH1
 *   right/ DRV2: FI=PA3 TIM2_CH4, BI=PA2 TIM2_CH3
 *   lift / DRV3: FI=PA1 TIM2_CH2, BI=PA0 TIM2_CH1 (reserved; not handled here)
 * Change pins/timers only in CubeMX and motor_board.c; the RZ7889 core is
 * independent of STM32 HAL and the concrete pin assignment. DRV3 must be
 * exposed through a separate lift-actuator service rather than the wheel API.
 */
/** @brief 初始化左右 RZ7889 实例并建立 PWM 输出安全初态。 */
bool MotorBoard_Init(const MotorBoardConfig *config);
/**
 * @brief 设置左右轮有符号 PWM，占空比范围为 -10000..10000。
 * @return 任一路 HAL 写入失败时返回 false，并尝试让该路进入 coast。
 */
bool MotorBoard_SetDuty(int16_t left_duty, int16_t right_duty);
/** @brief 让两路电机同时 coast 或 brake，并返回底层写入是否成功。 */
bool MotorBoard_StopAll(Rz7889StopMode mode);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BOARD_H */
