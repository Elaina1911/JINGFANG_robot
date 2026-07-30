#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool MotorOutput_Init(bool left_direction_inverted,
                      bool right_direction_inverted);

/* Only this gateway may apply non-zero wheel PWM. */
bool MotorOutput_SetDuty(int16_t left_duty,
                         int16_t right_duty,
                         uint32_t now_ms);

/* Call periodically after RobotState_Update() to remove output on any fault. */
void MotorOutput_EnforceSafety(uint32_t now_ms);
void MotorOutput_Coast(void);
void MotorOutput_Brake(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_OUTPUT_H */
