#include "app.h"

#include "app_config.h"
#include "cmsis_os2.h"
#include "communication.h"
#include "obstacle.h"
#include "platform.h"
#include "robot_state.h"

void App_Run(void *argument)
{
  static const ObstacleConfig obstacle_config = {
    .poll_period_ms = APP_OBSTACLE_POLL_PERIOD_MS,
    .sample_timeout_ms = APP_OBSTACLE_SAMPLE_TIMEOUT_MS,
    .recovery_initial_delay_ms = APP_OBSTACLE_RECOVERY_INITIAL_DELAY_MS,
    .recovery_max_delay_ms = APP_OBSTACLE_RECOVERY_MAX_DELAY_MS,
    .stop_distance_mm = {
      APP_OBSTACLE_FRONT_STOP_DISTANCE_MM,
      APP_OBSTACLE_SIDE_STOP_DISTANCE_MM,
      APP_OBSTACLE_SIDE_STOP_DISTANCE_MM
    },
    .release_distance_mm = {
      APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM,
      APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM,
      APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM
    }
  };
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
  if (!Obstacle_Start(&obstacle_config))
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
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
