#include "platform_motor.h"
#include "stm32h7xx_hal.h"

#include <assert.h>
#include <string.h>

int main(void)
{
  PlatformMotorDrive drive[PLATFORM_MOTOR_COUNT] = {0};

  memset(&g_tim2, 0, sizeof(g_tim2));
  memset(&g_tim3, 0, sizeof(g_tim3));
  assert(PlatformMotor_Init());

  drive[PLATFORM_MOTOR_1].fi_duty = 1000U;
  drive[PLATFORM_MOTOR_2].bi_duty = 500U;
  drive[PLATFORM_MOTOR_3].fi_duty = 250U;
  assert(PlatformMotor_Apply(drive));

  assert(g_tim3.CCR2 == 13750U);
  assert(g_tim3.CCR1 == 0U);
  assert(g_tim2.CCR4 == 0U);
  assert(g_tim2.CCR3 == 6875U);
  assert(g_tim2.CCR2 == 3437U);
  assert(g_tim2.CCR1 == 0U);

  drive[PLATFORM_MOTOR_1].bi_duty = 1U;
  assert(!PlatformMotor_Apply(drive));
  assert(g_tim2.CCR1 == 0U && g_tim2.CCR2 == 0U &&
         g_tim2.CCR3 == 0U && g_tim2.CCR4 == 0U);
  assert(g_tim3.CCR1 == 0U && g_tim3.CCR2 == 0U);

  drive[PLATFORM_MOTOR_1].bi_duty = 0U;
  assert(PlatformMotor_Apply(drive));
  PlatformMotor_ForceOffFromISR();
  assert(PlatformMotor_IsForceOff());
  assert(!PlatformMotor_Apply(drive));
  assert(g_tim2.CCR1 == 0U && g_tim2.CCR2 == 0U &&
         g_tim2.CCR3 == 0U && g_tim2.CCR4 == 0U);
  assert(g_tim3.CCR1 == 0U && g_tim3.CCR2 == 0U);

  assert(PlatformMotor_ClearForceOff());
  assert(!PlatformMotor_IsForceOff());
  assert(PlatformMotor_Apply(drive));

  return 0;
}
