#ifndef PLATFORM_MOTOR_H
#define PLATFORM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PLATFORM_MOTOR_COUNT 3U
#define PLATFORM_MOTOR_DUTY_MAX UINT16_C(1000)
#define PLATFORM_MOTOR_PWM_HZ UINT32_C(20000)

typedef enum
{
  PLATFORM_MOTOR_1 = 0,
  PLATFORM_MOTOR_2,
  PLATFORM_MOTOR_3
} PlatformMotorId;

typedef struct
{
  uint16_t fi_duty;
  uint16_t bi_duty;
} PlatformMotorDrive;

bool PlatformMotor_Init(void);
bool PlatformMotor_Apply(const PlatformMotorDrive drive[PLATFORM_MOTOR_COUNT]);
void PlatformMotor_StopAll(void);
void PlatformMotor_ForceOffFromISR(void);
bool PlatformMotor_ClearForceOff(void);
bool PlatformMotor_IsForceOff(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_MOTOR_H */
