#include "app.h"

#include "app_config.h"
#include "cmsis_os2.h"
#include "communication.h"
#include "platform.h"
#include "robot_state.h"

void App_Run(void *argument)
{
  uint32_t next_wakeup;
  uint32_t period_ticks;

  (void)argument;

  Platform_Init();
  if (!RobotState_Init(APP_COMMAND_TIMEOUT_MS))
  {
    Platform_Panic();
  }
  if (!Communication_Start(APP_PROTOCOL_MAX_FRAGMENT_SIZE))
  {
    RobotState_RaiseFault(ROBOT_FAULT_COMMUNICATION);
    Platform_Panic();
  }

  period_ticks = Platform_MillisecondsToKernelTicks(APP_SYSTEM_PERIOD_MS);
  next_wakeup = osKernelGetTickCount();

  for (;;)
  {
    RobotState_Update(Platform_TimeMilliseconds());

    next_wakeup += period_ticks;
    if (osDelayUntil(next_wakeup) != osOK)
    {
      RobotState_RaiseFault(ROBOT_FAULT_SCHEDULER);
      next_wakeup = osKernelGetTickCount();
    }
  }
}
