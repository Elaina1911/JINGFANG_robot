#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_OUTPUT_COUNT 3U
#define MOTOR_OUTPUT_COMMAND_MAX INT16_C(1000)

bool MotorOutput_Init(void);
bool MotorOutput_Apply(uint32_t now_ms,
                       const int16_t commands[MOTOR_OUTPUT_COUNT]);
void MotorOutput_Stop(void);
void MotorOutput_EmergencyStopFromISR(void);
bool MotorOutput_ClearEmergencyStop(uint32_t now_ms);
bool MotorOutput_IsEmergencyStopped(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_OUTPUT_H */
