#include "motor_output.h"

#include "platform_motor.h"
#include "robot_state.h"
#include "rz7889.h"

#include <stddef.h>

static bool s_initialized;

bool MotorOutput_Init(void)
{
  s_initialized = PlatformMotor_Init();
  PlatformMotor_StopAll();
  return s_initialized;
}

bool MotorOutput_Apply(uint32_t now_ms,
                       const int16_t commands[MOTOR_OUTPUT_COUNT])
{
  PlatformMotorDrive platform_drive[PLATFORM_MOTOR_COUNT] = {0};
  uint32_t motor;

  if (!s_initialized || (commands == NULL) ||
      PlatformMotor_IsForceOff() ||
      !RobotState_IsMotionAllowed(now_ms))
  {
    PlatformMotor_StopAll();
    return false;
  }

  for (motor = 0U; motor < MOTOR_OUTPUT_COUNT; ++motor)
  {
    Rz7889Drive drive = Rz7889_FromSignedCommand(commands[motor]);
    platform_drive[motor].fi_duty = drive.fi_duty;
    platform_drive[motor].bi_duty = drive.bi_duty;
  }

  if (!PlatformMotor_Apply(platform_drive))
  {
    PlatformMotor_StopAll();
    return false;
  }

  return true;
}

void MotorOutput_Stop(void)
{
  PlatformMotor_StopAll();
}

void MotorOutput_EmergencyStopFromISR(void)
{
  PlatformMotor_ForceOffFromISR();
}

bool MotorOutput_ClearEmergencyStop(uint32_t now_ms)
{
  if (!s_initialized || RobotState_IsMotionAllowed(now_ms))
  {
    return false;
  }

  PlatformMotor_StopAll();
  return PlatformMotor_ClearForceOff();
}

bool MotorOutput_IsEmergencyStopped(void)
{
  return PlatformMotor_IsForceOff();
}
