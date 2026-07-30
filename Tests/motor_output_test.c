#include "motor_output.h"
#include "platform_motor.h"
#include "robot_state.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static bool g_motion_allowed;
static bool g_platform_init_ok = true;
static bool g_platform_apply_ok = true;
static bool g_force_off;
static unsigned g_stop_count;
static unsigned g_apply_count;
static PlatformMotorDrive g_last_drive[PLATFORM_MOTOR_COUNT];

bool RobotState_IsMotionAllowed(uint32_t now_ms)
{
  (void)now_ms;
  return g_motion_allowed;
}

bool PlatformMotor_Init(void)
{
  return g_platform_init_ok;
}

bool PlatformMotor_Apply(const PlatformMotorDrive drive[PLATFORM_MOTOR_COUNT])
{
  ++g_apply_count;
  memcpy(g_last_drive, drive, sizeof(g_last_drive));
  return g_platform_apply_ok && !g_force_off;
}

void PlatformMotor_StopAll(void)
{
  ++g_stop_count;
  memset(g_last_drive, 0, sizeof(g_last_drive));
}

void PlatformMotor_ForceOffFromISR(void)
{
  g_force_off = true;
  PlatformMotor_StopAll();
}

bool PlatformMotor_ClearForceOff(void)
{
  g_force_off = false;
  return true;
}

bool PlatformMotor_IsForceOff(void)
{
  return g_force_off;
}

static void reset_mocks(void)
{
  g_motion_allowed = false;
  g_platform_init_ok = true;
  g_platform_apply_ok = true;
  g_force_off = false;
  g_stop_count = 0U;
  g_apply_count = 0U;
  memset(g_last_drive, 0, sizeof(g_last_drive));
}

int main(void)
{
  const int16_t command[MOTOR_OUTPUT_COUNT] = {250, -500, 1200};

  reset_mocks();
  assert(MotorOutput_Init());
  assert(g_stop_count == 1U);

  assert(!MotorOutput_Apply(10U, command));
  assert(g_apply_count == 0U);
  assert(g_stop_count == 2U);

  g_motion_allowed = true;
  assert(MotorOutput_Apply(20U, command));
  assert(g_apply_count == 1U);
  assert(g_last_drive[0].fi_duty == 250U);
  assert(g_last_drive[0].bi_duty == 0U);
  assert(g_last_drive[1].fi_duty == 0U);
  assert(g_last_drive[1].bi_duty == 500U);
  assert(g_last_drive[2].fi_duty == 1000U);
  assert(g_last_drive[2].bi_duty == 0U);

  MotorOutput_EmergencyStopFromISR();
  assert(MotorOutput_IsEmergencyStopped());
  assert(!MotorOutput_Apply(30U, command));

  assert(!MotorOutput_ClearEmergencyStop(30U));
  g_motion_allowed = false;
  assert(MotorOutput_ClearEmergencyStop(40U));
  assert(!MotorOutput_IsEmergencyStopped());

  g_motion_allowed = true;
  g_platform_apply_ok = false;
  assert(!MotorOutput_Apply(50U, command));

  return 0;
}
