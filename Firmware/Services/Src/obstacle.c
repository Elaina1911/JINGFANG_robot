#include "obstacle.h"

#include <stddef.h>
#include <string.h>

#include "cmsis_os2.h"
#include "platform.h"
#include "obstacle_policy.h"
#include "robot_state.h"

#define OBSTACLE_TASK_STACK_SIZE       4096U
#define OBSTACLE_READ_ERROR_LIMIT         3U

typedef struct
{
  ObstaclePolicy policy;
  TofSample sample;
  TofStatus status;
  uint32_t sample_time_ms;
  uint32_t next_recovery_ms;
  uint32_t recovery_delay_ms;
  uint8_t read_error_count;
  bool has_valid_sample;
  bool start_failed;
} ObstacleSensorRuntime;

typedef struct
{
  ObstacleConfig config;
  TofBoard board;
  ObstacleSensorRuntime sensor[TOF_BOARD_SENSOR_COUNT];
  uint32_t start_time_ms;
} ObstacleContext;

static ObstacleContext obstacle_context;
static ObstacleSnapshot obstacle_snapshot;
static uint32_t obstacle_snapshot_sequence;
static osMutexId_t obstacle_snapshot_mutex;
static osThreadId_t obstacle_task;

static bool Obstacle_ConfigValid(const ObstacleConfig *config)
{
  if ((config == NULL) || (config->poll_period_ms == 0U) ||
      (config->sample_timeout_ms == 0U) ||
      (config->recovery_initial_delay_ms == 0U) ||
      (config->recovery_max_delay_ms < config->recovery_initial_delay_ms))
  {
    return false;
  }

  for (uint32_t index = 0U;
       index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
       ++index)
  {
    if ((config->stop_distance_mm[index] == 0U) ||
        (config->release_distance_mm[index] <=
         config->stop_distance_mm[index]))
    {
      return false;
    }
  }
  return true;
}

static void Obstacle_Publish(const ObstacleSnapshot *snapshot)
{
  if (osMutexAcquire(obstacle_snapshot_mutex, osWaitForever) != osOK)
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    return;
  }

  obstacle_snapshot = *snapshot;
  obstacle_snapshot.sequence = ++obstacle_snapshot_sequence;
  (void)osMutexRelease(obstacle_snapshot_mutex);
}

bool Obstacle_GetSnapshot(ObstacleSnapshot *snapshot)
{
  if ((snapshot == NULL) || (obstacle_task == NULL) ||
      (obstacle_snapshot_mutex == NULL) || (__get_IPSR() != 0U))
  {
    return false;
  }

  if (osMutexAcquire(obstacle_snapshot_mutex, 0U) != osOK)
  {
    return false;
  }

  *snapshot = obstacle_snapshot;
  (void)osMutexRelease(obstacle_snapshot_mutex);
  return true;
}

static void Obstacle_ScheduleRecovery(ObstacleSensorRuntime *runtime,
                                      uint32_t now_ms)
{
  runtime->next_recovery_ms = now_ms + runtime->recovery_delay_ms;
  if (runtime->recovery_delay_ms <
      obstacle_context.config.recovery_max_delay_ms)
  {
    uint32_t next_delay = runtime->recovery_delay_ms * 2U;
    runtime->recovery_delay_ms =
      (next_delay < runtime->recovery_delay_ms) ?
        obstacle_context.config.recovery_max_delay_ms :
        (next_delay > obstacle_context.config.recovery_max_delay_ms) ?
          obstacle_context.config.recovery_max_delay_ms : next_delay;
  }
}

static void Obstacle_TryStartSensor(TofBoardSensor sensor, uint32_t now_ms)
{
  ObstacleSensorRuntime *runtime = &obstacle_context.sensor[sensor];
  TofStatus status;

  if (TofBoard_IsInitialized(&obstacle_context.board, sensor) ||
      ((int32_t)(now_ms - runtime->next_recovery_ms) < 0))
  {
    return;
  }

  status = TofBoard_StartSensor(&obstacle_context.board, sensor);
  now_ms = Platform_TimeMilliseconds();
  runtime->status = status;
  runtime->read_error_count = 0U;
  runtime->has_valid_sample = false;
  runtime->sample_time_ms = 0U;
  runtime->sample = (TofSample){0};
  if (status == TOF_STATUS_OK)
  {
    runtime->start_failed = false;
    runtime->recovery_delay_ms =
      obstacle_context.config.recovery_initial_delay_ms;
    runtime->next_recovery_ms = now_ms + runtime->recovery_delay_ms;
    ObstaclePolicy_Reset(&runtime->policy);
  }
  else
  {
    runtime->start_failed = true;
    Obstacle_ScheduleRecovery(runtime, now_ms);
  }
}

static void Obstacle_ReadSensor(TofBoardSensor sensor, uint32_t now_ms)
{
  ObstacleSensorRuntime *runtime = &obstacle_context.sensor[sensor];
  TofSample sample;
  TofStatus status;

  if (!TofBoard_IsInitialized(&obstacle_context.board, sensor))
  {
    return;
  }

  status = TofBoard_Read(&obstacle_context.board, sensor, &sample);
  runtime->status = status;
  if (status == TOF_STATUS_NOT_READY)
  {
    return;
  }
  if (status != TOF_STATUS_OK)
  {
    if (runtime->read_error_count < UINT8_MAX)
    {
      runtime->read_error_count++;
    }
    if (runtime->read_error_count >= OBSTACLE_READ_ERROR_LIMIT)
    {
      TofBoard_ShutdownSensor(&obstacle_context.board, sensor);
      Obstacle_ScheduleRecovery(runtime, now_ms);
    }
    return;
  }

  runtime->read_error_count = 0U;
  runtime->sample = sample;
  runtime->has_valid_sample = sample.valid;
  runtime->sample_time_ms = now_ms;
}

static void Obstacle_UpdateSnapshot(uint32_t now_ms)
{
  ObstacleSnapshot snapshot = {0};
  bool all_healthy = true;

  snapshot.published_time_ms = now_ms;
  for (uint32_t index = 0U;
       index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
       ++index)
  {
    ObstacleSensorRuntime *runtime = &obstacle_context.sensor[index];
    ObstaclePolicyResult result = ObstaclePolicy_Evaluate(
      &runtime->policy,
      runtime->has_valid_sample,
      runtime->sample.distance_mm,
      runtime->sample_time_ms,
      now_ms);
    uint32_t mask = TOF_BOARD_SENSOR_MASK(index);
    bool initialized = TofBoard_IsInitialized(
      &obstacle_context.board, (TofBoardSensor)index);

    if (initialized)
    {
      snapshot.initialized_mask |= mask;
    }
    if (initialized && !result.unavailable)
    {
      snapshot.valid_mask |= mask;
    }
    else
    {
      snapshot.unavailable_mask |= mask;
    }
    if (result.blocked)
    {
      snapshot.blocked_mask |= mask;
    }
    snapshot.distance_mm[index] = runtime->sample.distance_mm;
    snapshot.range_status[index] = runtime->sample.range_status;
    snapshot.sample_time_ms[index] = runtime->sample_time_ms;
    snapshot.status[index] = runtime->status;

    if ((snapshot.initialized_mask & mask) == 0U ||
        (snapshot.valid_mask & mask) == 0U ||
        runtime->start_failed)
    {
      all_healthy = false;
    }
  }

  Obstacle_Publish(&snapshot);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT,
                              (snapshot.blocked_mask &
                               TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_FRONT))
                                != 0U);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR,
                              snapshot.unavailable_mask != 0U);

  if (!all_healthy &&
      (((uint32_t)(now_ms - obstacle_context.start_time_ms) >=
        obstacle_context.config.sample_timeout_ms) ||
       (snapshot.initialized_mask != TOF_BOARD_ALL_SENSORS_MASK)))
  {
    RobotState_RaiseFault(ROBOT_FAULT_OBSTACLE_SENSOR);
  }
  else if (all_healthy)
  {
    RobotState_ClearFaults(ROBOT_FAULT_OBSTACLE_SENSOR);
  }
}

static void Obstacle_Task(void *argument)
{
  (void)argument;
  obstacle_context.start_time_ms = Platform_TimeMilliseconds();

  (void)TofBoard_Init(&obstacle_context.board);
  for (;;)
  {
    for (uint32_t index = 0U;
         index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
         ++index)
    {
      uint32_t now_ms = Platform_TimeMilliseconds();

      Obstacle_TryStartSensor((TofBoardSensor)index, now_ms);
      now_ms = Platform_TimeMilliseconds();
      Obstacle_ReadSensor((TofBoardSensor)index, now_ms);
    }
    Obstacle_UpdateSnapshot(Platform_TimeMilliseconds());

    if (osDelay(Platform_MillisecondsToKernelTicks(
          obstacle_context.config.poll_period_ms)) != osOK)
    {
      RobotState_RaiseFault(ROBOT_FAULT_SCHEDULER);
    }
  }
}

bool Obstacle_Start(const ObstacleConfig *config)
{
  static const osMutexAttr_t snapshot_mutex_attributes = {
    .name = "obstacleSnapshot",
    .attr_bits = osMutexPrioInherit
  };
  static const osThreadAttr_t task_attributes = {
    .name = "obstacleTask",
    .stack_size = OBSTACLE_TASK_STACK_SIZE,
    .priority = osPriorityAboveNormal
  };

  if (!Obstacle_ConfigValid(config) || (obstacle_task != NULL))
  {
    return false;
  }

  (void)memset(&obstacle_context, 0, sizeof(obstacle_context));
  obstacle_context.config = *config;
  for (uint32_t index = 0U;
       index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
       ++index)
  {
    if (!ObstaclePolicy_Init(
          &obstacle_context.sensor[index].policy,
          config->stop_distance_mm[index],
          config->release_distance_mm[index],
          config->sample_timeout_ms))
    {
      return false;
    }
    obstacle_context.sensor[index].status = TOF_STATUS_NOT_INITIALIZED;
    obstacle_context.sensor[index].recovery_delay_ms =
      config->recovery_initial_delay_ms;
  }

  obstacle_snapshot = (ObstacleSnapshot){0};
  obstacle_snapshot_sequence = 0U;
  obstacle_snapshot_mutex = osMutexNew(&snapshot_mutex_attributes);
  if (obstacle_snapshot_mutex == NULL)
  {
    return false;
  }
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR, true);
  obstacle_task = osThreadNew(Obstacle_Task, NULL, &task_attributes);
  if (obstacle_task == NULL)
  {
    RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR, false);
    (void)osMutexDelete(obstacle_snapshot_mutex);
    obstacle_snapshot_mutex = NULL;
    return false;
  }
  return true;
}
