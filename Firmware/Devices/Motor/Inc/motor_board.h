#ifndef MOTOR_BOARD_H
#define MOTOR_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "rz7889.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  bool left_direction_inverted;
  bool right_direction_inverted;
} MotorBoardConfig;

/*
 * Board mapping from the current schematic:
 *   left / DRV1: FI=PA7 TIM3_CH2, BI=PA6 TIM3_CH1
 *   right/ DRV2: FI=PA3 TIM2_CH4, BI=PA2 TIM2_CH3
 * Change pins/timers only in CubeMX and motor_board.c; the RZ7889 core is
 * independent of STM32 HAL and the concrete pin assignment.
 */
bool MotorBoard_Init(const MotorBoardConfig *config);
bool MotorBoard_SetDuty(int16_t left_duty, int16_t right_duty);
bool MotorBoard_StopAll(Rz7889StopMode mode);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_BOARD_H */
