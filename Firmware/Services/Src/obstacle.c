/**
 * @file obstacle.c
 * @brief 五路 ToF 轮询、故障退避和避障安全状态服务。
 *
 * 传感器按左侧、左前、中前、右前、右侧排列。每路独立维护初始化、测量错误
 * 和恢复退避；前方三路任一 blocked 映射为全局运动禁止，正侧向 blocked 只
 * 进入快照供导航/上位机使用。任一路持续不可用会置传感器故障。
 */
#include "obstacle.h"

#include <stddef.h>
#include <string.h>
#include <stdatomic.h>

#include "cmsis_os2.h"
#include "main.h"
#include "platform.h"
#include "obstacle_policy.h"
#include "robot_state.h"

#define OBSTACLE_TASK_STACK_SIZE       4096U
#define OBSTACLE_READ_ERROR_LIMIT         3U

typedef struct
{
  /** 该方向的停止/释放滞回策略状态。 */
  ObstaclePolicy policy;
  /** 最近一次底层读取到的距离样本。 */
  TofSample sample;
  /** 最近一次读取或启动操作的底层状态码。 */
  TofStatus status;
  /** sample 的采集时间，单位 ms；0 表示尚无有效样本。 */
  uint32_t sample_time_ms;
  /** 启动或最近一条完整量测的时间；无效量测仍证明器件在出数。 */
  uint32_t last_measurement_ms;
  /** 下一次允许尝试启动该路传感器的 tick，单位 ms。 */
  uint32_t next_recovery_ms;
  /** 当前指数退避步长，单位 ms。 */
  uint32_t recovery_delay_ms;
  /** 连续非 NOT_READY 读取错误次数。 */
  uint8_t read_error_count;
  /** 是否至少得到过一次可用于策略判断的有效样本。 */
  bool has_valid_sample;
  /** 最近一次启动失败；用于区分初始化故障和运行时读故障。 */
  bool start_failed;
  uint32_t last_poll_ms;
  uint32_t max_poll_gap_ms;
  bool poll_seen;
  uint8_t recovery_reason;
} ObstacleSensorRuntime;

typedef struct
{
  /** 运行时复制的轮询、阈值和恢复配置。 */
  ObstacleConfig config;
  /** 五路传感器的 XSHUT、I2C 地址和厂商驱动状态。 */
  TofBoard board;
  /** 每路独立故障计数、退避和策略状态。 */
  ObstacleSensorRuntime sensor[TOF_BOARD_SENSOR_COUNT];
  /** 服务启动时间，单位 ms，用于启动阶段的恢复节奏。 */
  uint32_t start_time_ms;
} ObstacleContext;

/** 轮询任务拥有 runtime；board 的单路访问按 lifecycle 与恢复任务交接。 */
static ObstacleContext obstacle_context;
/** 已发布给控制/通信任务的完整 ToF 快照。 */
static ObstacleSnapshot obstacle_snapshot;
/** 快照发布序号，受 snapshot mutex 保护。 */
static uint32_t obstacle_snapshot_sequence;
/** 保护 obstacle_snapshot 的互斥量。 */
static osMutexId_t obstacle_snapshot_mutex;
/** ToF 轮询任务句柄，用于判断服务是否已启动。 */
static osThreadId_t obstacle_task;
static osThreadId_t obstacle_recovery_task;
typedef enum { SENSOR_OFFLINE, SENSOR_RUNNING, SENSOR_QUEUED,
               SENSOR_STARTING, SENSOR_START_DONE } SensorLifecycle;
typedef struct {
  _Atomic uint32_t state;
  _Atomic uint32_t attempts;
  TofStatus result;
  uint32_t completed_ms;
} ObstacleRecoveryJob;
static ObstacleRecoveryJob recovery_jobs[TOF_BOARD_SENSOR_COUNT];
static TofReadTrace front_center_trace_cache;

/* Release/acquire state handoff: the worker alone touches a STARTING device.
 * Only the polling task owns sensor runtime/policies and publishes snapshots. */
static bool Obstacle_SensorRunning(TofBoardSensor sensor)
{
  return atomic_load(&recovery_jobs[sensor].state) == SENSOR_RUNNING;
}

static void Obstacle_RecoveryTask(void *argument)
{
  (void)argument;
  for (;;)
  {
    for (uint32_t i = 0U; i < TOF_BOARD_SENSOR_COUNT; ++i)
    {
      ObstacleRecoveryJob *job = &recovery_jobs[i];
      if (atomic_load(&job->state) != SENSOR_QUEUED) { continue; }
      atomic_store(&job->state, SENSOR_STARTING);
      atomic_fetch_add(&job->attempts, 1U);
      job->result = TofBoard_StartSensor(&obstacle_context.board, (TofBoardSensor)i);
      job->completed_ms = Platform_TimeMilliseconds();
      atomic_store(&job->state, SENSOR_START_DONE);
    }
    if (osDelay(Platform_MillisecondsToKernelTicks(obstacle_context.config.poll_period_ms)) != osOK)
    { RobotState_RaiseFault(ROBOT_FAULT_SCHEDULER); }
  }
}

/** @brief 每周期优先服务前方安全扇区，再处理左右正侧向信息。 */
static const TofBoardSensor obstacle_poll_order[TOF_BOARD_SENSOR_COUNT] = {
  TOF_BOARD_SENSOR_FRONT_CENTER,
  TOF_BOARD_SENSOR_LEFT_FRONT,
  TOF_BOARD_SENSOR_RIGHT_FRONT,
  TOF_BOARD_SENSOR_LEFT_SIDE,
  TOF_BOARD_SENSOR_RIGHT_SIDE
};

/** @brief 校验任务周期、样本超时和恢复退避等服务级配置。 */
static bool Obstacle_ConfigValid(const ObstacleConfig *config)
{
  if ((config == NULL) || (config->poll_period_ms == 0U) ||
      (config->sample_timeout_ms == 0U) ||
      (config->recovery_initial_delay_ms == 0U) ||
      (config->recovery_max_delay_ms < config->recovery_initial_delay_ms))
  {
    return false;
  }
  return true;
}

/** @brief 在 mutex 保护下发布完整五路快照并递增 sequence。 */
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

/** @brief 非阻塞复制最近一次避障快照；ISR 中禁止调用。 */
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

/**
 * @brief 安排单路传感器的指数退避恢复，延迟从 initial 加倍到 max。
 * @note 只改变该路 next_recovery_ms，不影响其他四路正常测量。
 */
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

/**
 * @brief 退避到期只提交请求；消费恢复任务完成结果后更新测量/策略状态。
 * @note 主轮询不执行初始化。启动失败保留 start_failed 并重新安排退避。
 */
static void Obstacle_TryStartSensor(TofBoardSensor sensor, uint32_t now_ms)
{
  ObstacleSensorRuntime *runtime = &obstacle_context.sensor[sensor];
  TofStatus status;

  ObstacleRecoveryJob *job = &recovery_jobs[sensor];
  const uint32_t state = atomic_load(&job->state);
  if (state == SENSOR_OFFLINE && ((int32_t)(now_ms - runtime->next_recovery_ms) >= 0))
  {
    atomic_store(&job->state, SENSOR_QUEUED);
    return;
  }
  if (state != SENSOR_START_DONE)
  {
    return;
  }

  status = job->result;
  now_ms = job->completed_ms;
  runtime->status = status;
  runtime->read_error_count = 0U;
  runtime->has_valid_sample = false;
  runtime->sample_time_ms = 0U;
  runtime->last_measurement_ms = now_ms;
  runtime->sample = (TofSample){0};
  runtime->poll_seen = false;
  atomic_store(&job->state, status == TOF_STATUS_OK ? SENSOR_RUNNING : SENSOR_OFFLINE);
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

/**
 * @brief 读取一路 ToF；连续 3 次非 OK 会关闭该路并进入恢复退避。
 * @note NOT_READY 不计总线错误；超过样本超时时间仍未出数则单路退避恢复。
 */
static void Obstacle_ReadSensor(TofBoardSensor sensor, uint32_t now_ms)
{
  ObstacleSensorRuntime *runtime = &obstacle_context.sensor[sensor];
  TofSample sample;
  TofStatus status;

  if (!Obstacle_SensorRunning(sensor))
  {
    return;
  }

  status = TofBoard_Read(&obstacle_context.board, sensor, &sample);
  now_ms = Platform_TimeMilliseconds();
  if (runtime->poll_seen && (uint32_t)(now_ms - runtime->last_poll_ms) > runtime->max_poll_gap_ms)
  { runtime->max_poll_gap_ms = now_ms - runtime->last_poll_ms; }
  runtime->last_poll_ms = now_ms;
  runtime->poll_seen = true;
  runtime->status = status;
  if (status == TOF_STATUS_NOT_READY)
  {
    if ((uint32_t)(now_ms - runtime->last_measurement_ms) >=
        obstacle_context.config.sample_timeout_ms)
    {
      /* 测距已停滞；与正常预算等待、持续返回无效光学量测分别处理。 */
      runtime->status = TOF_STATUS_TIMEOUT;
      runtime->recovery_reason = 1U;
      runtime->has_valid_sample = false;
      TofBoard_ShutdownSensor(&obstacle_context.board, sensor);
      atomic_store(&recovery_jobs[sensor].state, SENSOR_OFFLINE);
      Obstacle_ScheduleRecovery(runtime, now_ms);
    }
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
      /* 连续错误后先硬件关闭，避免坏状态持续占用 I2C，再走退避重启。 */
      runtime->recovery_reason = 2U;
      TofBoard_ShutdownSensor(&obstacle_context.board, sensor);
      atomic_store(&recovery_jobs[sensor].state, SENSOR_OFFLINE);
      Obstacle_ScheduleRecovery(runtime, now_ms);
    }
    return;
  }

  runtime->read_error_count = 0U;
  runtime->last_measurement_ms = now_ms;
  runtime->sample = sample;
  runtime->has_valid_sample = sample.valid;
  runtime->sample_time_ms = now_ms;
}

/**
 * @brief 合并五路测量、执行停止/释放滞回并更新 RobotState 运动禁止位。
 *
 * 初始化完成且样本新鲜才算 all_healthy。前方扇区 blocked 设置 OBSTACLE_FRONT；
 * 任一路 unavailable 设置 OBSTACLE_SENSOR，安全闸门由 RobotState 决定。
 */
static void Obstacle_UpdateSnapshot(uint32_t now_ms)
{
  ObstacleSnapshot snapshot = {0};
  bool all_healthy = true;

  snapshot.published_time_ms = now_ms;
  const ObstacleSensorRuntime *center = &obstacle_context.sensor[TOF_BOARD_SENSOR_FRONT_CENTER];
  const uint32_t center_state = atomic_load(&recovery_jobs[TOF_BOARD_SENSOR_FRONT_CENTER].state);
  if (center_state != SENSOR_QUEUED && center_state != SENSOR_STARTING)
  { (void)TofBoard_GetFrontCenterTrace(&obstacle_context.board, &front_center_trace_cache); }
  snapshot.front_center_trace = front_center_trace_cache;
  snapshot.front_center_start_count = atomic_load(&recovery_jobs[TOF_BOARD_SENSOR_FRONT_CENTER].attempts);
  snapshot.front_center_max_poll_gap_ms = center->max_poll_gap_ms;
  snapshot.front_center_last_measurement_ms = center->last_measurement_ms;
  snapshot.front_center_error_count = center->read_error_count;
  snapshot.front_center_recovery_reason = center->recovery_reason;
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
    bool initialized = Obstacle_SensorRunning((TofBoardSensor)index);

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

    if (!initialized || result.unavailable || runtime->start_failed)
    {
      all_healthy = false;
    }
  }

  Obstacle_Publish(&snapshot);
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT,
                              (snapshot.blocked_mask &
                               TOF_BOARD_FRONT_SECTOR_MASK)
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

/** @brief 周期轮询五路 ToF、尝试恢复离线设备并发布合并快照。 */
static void Obstacle_Task(void *argument)
{
  (void)argument;
  obstacle_context.start_time_ms = Platform_TimeMilliseconds();

  if (!TofBoard_Init(&obstacle_context.board))
  { RobotState_RaiseFault(ROBOT_FAULT_HARDWARE); return; }
  for (;;)
  {
    for (uint32_t order_index = 0U;
         order_index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
         ++order_index)
    {
      TofBoardSensor sensor = obstacle_poll_order[order_index];
      uint32_t now_ms = Platform_TimeMilliseconds();

      Obstacle_TryStartSensor(sensor, now_ms);
      now_ms = Platform_TimeMilliseconds();
      Obstacle_ReadSensor(sensor, now_ms);
    }
    Obstacle_UpdateSnapshot(Platform_TimeMilliseconds());

    if (osDelay(Platform_MillisecondsToKernelTicks(
          obstacle_context.config.poll_period_ms)) != osOK)
    {
      RobotState_RaiseFault(ROBOT_FAULT_SCHEDULER);
    }
  }
}

/**
 * @brief 校验配置、建立快照互斥量并创建避障任务。
 * @note 启动瞬间先置传感器不可用 inhibit，直到五路均初始化且样本新鲜才解除。
 */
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

  if (!Obstacle_ConfigValid(config) || (obstacle_task != NULL) || (obstacle_recovery_task != NULL))
  {
    return false;
  }

  (void)memset(&obstacle_context, 0, sizeof(obstacle_context));
  obstacle_context.config = *config;
  memset(&front_center_trace_cache, 0, sizeof(front_center_trace_cache));
  for (uint32_t index = 0U;
       index < (uint32_t)TOF_BOARD_SENSOR_COUNT;
       ++index)
  {
    atomic_init(&recovery_jobs[index].state, SENSOR_OFFLINE);
    atomic_init(&recovery_jobs[index].attempts, 0U);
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

  obstacle_snapshot = (ObstacleSnapshot){.unavailable_mask = TOF_BOARD_ALL_SENSORS_MASK};
  obstacle_snapshot_sequence = 0U;
  obstacle_snapshot_mutex = osMutexNew(&snapshot_mutex_attributes);
  if (obstacle_snapshot_mutex == NULL)
  {
    return false;
  }
  RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR, true);
  static const osThreadAttr_t recovery_attributes = {
    .name = "tofRecovery", .stack_size = OBSTACLE_TASK_STACK_SIZE,
    .priority = osPriorityLow /* Share background time with ADC; do not starve battery sampling. */
  };
  obstacle_recovery_task = osThreadNew(Obstacle_RecoveryTask, NULL, &recovery_attributes);
  if (obstacle_recovery_task == NULL)
  {
    (void)osMutexDelete(obstacle_snapshot_mutex);
    obstacle_snapshot_mutex = NULL;
    return false;
  }
  obstacle_task = osThreadNew(Obstacle_Task, NULL, &task_attributes);
  if (obstacle_task == NULL)
  {
    if (osThreadTerminate(obstacle_recovery_task) != osOK)
    { RobotState_RaiseFault(ROBOT_FAULT_INTERNAL); return false; }
    obstacle_recovery_task = NULL;
    RobotState_SetMotionInhibit(ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR, false);
    (void)osMutexDelete(obstacle_snapshot_mutex);
    obstacle_snapshot_mutex = NULL;
    return false;
  }
  return true;
}
