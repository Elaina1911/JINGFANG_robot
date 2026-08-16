/**
 * @file app.c
 * @brief 独立升降杆测试固件的 RTOS 任务入口。
 */
#include "app.h"

#include <stdint.h>

#include "cmsis_os2.h"
#include "lift_test.h"

/** @brief 运行一次点动测试；结束或失败后永久保持 DRV3 coast。 */
void App_Run(void *argument)
{
  (void)argument;

  if (!LiftTest_RunBlocking())
  {
    LiftTest_EmergencyCoast();
  }

  for (;;)
  {
    LiftTest_EmergencyCoast();
    (void)osDelay(osKernelGetTickFreq());
  }
}
