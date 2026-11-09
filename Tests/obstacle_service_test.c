/**
 * @file obstacle_service_test.c
 * @brief 五路 ToF 避障服务的主机测试。
 *
 * 测试通过可控的 ToF 板级桩和一次任务周期跳出机制，验证从左侧到右侧的
 * 五路资源实际都参与初始化与快照，前方三路阻挡映射为运动禁止，正侧向
 * 阻挡只回传，以及样本失效后的 unavailable/fault 安全路径。
 */
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "obstacle.h"
#include "robot_state.h"
#include "tof_board.h"

/** @brief 测试断言失败时打印具体条件。 */
#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                           \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

static void (*captured_task)(void *argument);
static void (*captured_recovery_task)(void *argument);
static jmp_buf *task_exit;
static void RunTaskCycle(void (*task)(void *));
static bool slow_start;
static bool slow_start_healthy;
static TofBoardSensor slow_sensor = TOF_BOARD_SENSOR_LEFT_SIDE;
static bool initializing[TOF_BOARD_SENSOR_COUNT];
static bool ownership_violation;
static const char *failed_thread_name;
static unsigned terminated_threads;
static int32_t recovery_priority, polling_priority;
static uint32_t fake_now_ms;
static TofSample fake_samples[TOF_BOARD_SENSOR_COUNT];
static TofStatus fake_read_status[TOF_BOARD_SENSOR_COUNT];
static uint32_t start_count[TOF_BOARD_SENSOR_COUNT];
static RobotMotionInhibitMask active_inhibits;
static RobotFaultMask raised_faults;
static RobotFaultMask cleared_faults;
static int test_mutex_token;
bool TofBoard_GetFrontCenterTrace(const TofBoard *board, TofReadTrace *trace)
{
  (void)board;
  if (initializing[TOF_BOARD_SENSOR_FRONT_CENTER]) { ownership_violation = true; }
  memset(trace, 0, sizeof(*trace)); return true;
}

/** @brief 避障快照读取测试始终运行在模拟任务上下文。 */
uint32_t __get_IPSR(void)
{
  return 0U;
}

/** @brief 捕获避障任务入口；测试按需推进一个周期。 */
osThreadId_t osThreadNew(void (*func)(void *argument),
                         void *argument,
                         const osThreadAttr_t *attributes)
{
  (void)argument;
  if (failed_thread_name != NULL && strcmp(attributes->name, failed_thread_name) == 0)
  { return NULL; }
  if (strcmp(attributes->name, "tofRecovery") == 0)
  { captured_recovery_task = func; recovery_priority = attributes->priority; }
  else { captured_task = func; polling_priority = attributes->priority; }
  return (osThreadId_t)0x1U;
}
osStatus_t osThreadTerminate(osThreadId_t id)
{ (void)id; terminated_threads++; captured_recovery_task = NULL; return osOK; }

/** @brief 在避障任务完成一个轮询周期后跳出无限循环。 */
osStatus_t osDelay(uint32_t ticks)
{
  (void)ticks;
  if (task_exit != NULL)
  {
    longjmp(*task_exit, 1);
  }
  return osOK;
}

osMutexId_t osMutexNew(const osMutexAttr_t *attributes)
{
  (void)attributes;
  return &test_mutex_token;
}

osStatus_t osMutexAcquire(osMutexId_t mutex_id, uint32_t timeout)
{
  (void)timeout;
  return (mutex_id == &test_mutex_token) ? osOK : osError;
}

osStatus_t osMutexRelease(osMutexId_t mutex_id)
{
  return (mutex_id == &test_mutex_token) ? osOK : osError;
}

osStatus_t osMutexDelete(osMutexId_t mutex_id)
{
  return (mutex_id == &test_mutex_token) ? osOK : osError;
}

uint32_t Platform_TimeMilliseconds(void)
{
  return fake_now_ms;
}

uint32_t Platform_MillisecondsToKernelTicks(uint32_t milliseconds)
{
  return (milliseconds == 0U) ? 1U : milliseconds;
}

/** @brief 模拟五路 XSHUT/板级状态清零。 */
bool TofBoard_Init(TofBoard *board)
{
  bool already_initialized = false;

  if (board == NULL)
  {
    return false;
  }
  for (uint32_t index = 0U; index < TOF_BOARD_SENSOR_COUNT; ++index)
  {
    already_initialized = already_initialized || board->initialized[index];
  }
  if (already_initialized)
  {
    /* 多次调用捕获的任务入口只用于模拟同一线程的后续周期。 */
    return true;
  }
  memset(board, 0, sizeof(*board));
  return true;
}

void TofBoard_ShutdownAll(TofBoard *board)
{
  if (board != NULL)
  {
    memset(board, 0, sizeof(*board));
  }
}

void TofBoard_ShutdownSensor(TofBoard *board, TofBoardSensor sensor)
{
  if ((board != NULL) && (sensor < TOF_BOARD_SENSOR_COUNT))
  {
    board->initialized[sensor] = false;
  }
}

/** @brief 五路传感器均模拟成功启动，验证服务没有漏掉任何物理资源。 */
TofStatus TofBoard_StartSensor(TofBoard *board, TofBoardSensor sensor)
{
  if ((board == NULL) || (sensor >= TOF_BOARD_SENSOR_COUNT))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  board->initialized[sensor] = true;
  start_count[sensor]++;
  if (sensor == slow_sensor && slow_start)
  {
    initializing[sensor] = true;
    board->initialized[sensor] = false;
    slow_start_healthy = true;
    const uint32_t other_mask = TOF_BOARD_ALL_SENSORS_MASK & ~TOF_BOARD_SENSOR_MASK(sensor);
    /* During a 1 s init, preempt the low-priority worker every 10 ms.
     * The old one-task design cannot run its poller while this call is blocked. */
    for (unsigned i = 0; i < 100U; ++i)
    {
      fake_now_ms += 10U;
      if (captured_recovery_task != NULL) { RunTaskCycle(captured_task); }
      ObstacleSnapshot s = {0};
      if (!Obstacle_GetSnapshot(&s) ||
          (s.valid_mask & other_mask) != other_mask)
      { slow_start_healthy = false; }
      for (unsigned k = 0; k < TOF_BOARD_SENSOR_COUNT; ++k)
      {
        if (k != sensor && fake_now_ms - s.sample_time_ms[k] >= 150U)
        { slow_start_healthy = false; }
      }
    }
    initializing[sensor] = false;
    return TOF_STATUS_NOT_PRESENT;
  }
  return TOF_STATUS_OK;
}

/** @brief 返回当前方向的可控距离样本。 */
TofStatus TofBoard_Read(TofBoard *board, TofBoardSensor sensor,
                        TofSample *sample)
{
  if ((board == NULL) || (sample == NULL) ||
      (sensor >= TOF_BOARD_SENSOR_COUNT))
  {
    return TOF_STATUS_INVALID_ARGUMENT;
  }
  if (initializing[sensor]) { ownership_violation = true; }
  if (!board->initialized[sensor])
  {
    return TOF_STATUS_NOT_INITIALIZED;
  }
  *sample = fake_samples[sensor];
  return fake_read_status[sensor];
}

bool TofBoard_IsInitialized(const TofBoard *board, TofBoardSensor sensor)
{
  return (board != NULL) && (sensor < TOF_BOARD_SENSOR_COUNT) &&
         board->initialized[sensor];
}

/** @brief 记录 front 阻挡和整体传感器不可用禁止位的变更。 */
void RobotState_SetMotionInhibit(RobotMotionInhibitMask inhibits,
                                 bool active)
{
  if (active)
  {
    active_inhibits |= inhibits;
  }
  else
  {
    active_inhibits &= ~inhibits;
  }
}

void RobotState_RaiseFault(RobotFaultMask faults)
{
  raised_faults |= faults;
}

void RobotState_ClearFaults(RobotFaultMask faults)
{
  cleared_faults |= faults;
  raised_faults &= ~faults;
}

/** @brief 执行一次完整五路 ToF 任务周期，并从 osDelay 跳回测试调用者。 */
static void RunTaskCycle(void (*task)(void *))
{
  jmp_buf local_exit;
  jmp_buf *previous_exit = task_exit;
  task_exit = &local_exit;
  if (setjmp(local_exit) == 0)
  {
    task(NULL);
  }
  task_exit = previous_exit;
}
static void RunOneTaskCycle(void)
{
  RunTaskCycle(captured_task);
  if (captured_recovery_task != NULL) { RunTaskCycle(captured_recovery_task); }
  RunTaskCycle(captured_task);
}

/** @brief 验证非法阈值和恢复时间配置被拒绝。 */
static int TestConfigValidation(void)
{
  ObstacleConfig config = {0};

  CHECK(!Obstacle_Start(NULL));
  config.poll_period_ms = 10U;
  config.sample_timeout_ms = 150U;
  config.recovery_initial_delay_ms = 500U;
  config.recovery_max_delay_ms = 1000U;
  config.stop_distance_mm[TOF_BOARD_SENSOR_LEFT_SIDE] = 50U;
  config.release_distance_mm[TOF_BOARD_SENSOR_LEFT_SIDE] = 51U;
  config.stop_distance_mm[TOF_BOARD_SENSOR_LEFT_FRONT] = 50U;
  config.release_distance_mm[TOF_BOARD_SENSOR_LEFT_FRONT] = 51U;
  config.stop_distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER] = 50U;
  config.release_distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER] = 51U;
  config.stop_distance_mm[TOF_BOARD_SENSOR_RIGHT_FRONT] = 50U;
  config.release_distance_mm[TOF_BOARD_SENSOR_RIGHT_FRONT] = 51U;
  config.stop_distance_mm[TOF_BOARD_SENSOR_RIGHT_SIDE] = 50U;
  config.release_distance_mm[TOF_BOARD_SENSOR_RIGHT_SIDE] = 51U;
  config.release_distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER] =
    config.stop_distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER];
  CHECK(!Obstacle_Start(&config));
  config.release_distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER] = 51U;
  failed_thread_name = "tofRecovery";
  CHECK(!Obstacle_Start(&config));
  failed_thread_name = "obstacleTask";
  CHECK(!Obstacle_Start(&config));
  CHECK(terminated_threads == 1U);
  failed_thread_name = NULL;
  CHECK(Obstacle_Start(&config));
  CHECK(!Obstacle_Start(&config));
  CHECK(captured_task != NULL);
  CHECK(recovery_priority == osPriorityLow && recovery_priority < polling_priority);
  ObstacleSnapshot initial;
  CHECK(Obstacle_GetSnapshot(&initial));
  CHECK(initial.valid_mask == 0U && initial.unavailable_mask == TOF_BOARD_ALL_SENSORS_MASK);
  return 0;
}

/** @brief 验证五路初始化、中前阻挡和正侧向信息位图。 */
static int TestBlockedSnapshot(void)
{
  ObstacleSnapshot snapshot;

  for (uint32_t index = 0U; index < TOF_BOARD_SENSOR_COUNT; ++index)
  {
    fake_samples[index] =
      (TofSample){.distance_mm = 150U, .range_status = 0U, .valid = true};
  }
  fake_samples[TOF_BOARD_SENSOR_FRONT_CENTER].distance_mm = 50U;
  fake_samples[TOF_BOARD_SENSOR_LEFT_SIDE].distance_mm = 50U;

  RunTaskCycle(captured_task);
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.initialized_mask == 0U); /* Requests are not initialized devices. */
  CHECK(snapshot.front_center_start_count == 0U);
  CHECK(captured_recovery_task != NULL);
  RunTaskCycle(captured_recovery_task);
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.initialized_mask == 0U); /* Completion must be consumed by the owner. */
  RunTaskCycle(captured_task);
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 2U);
  CHECK(snapshot.initialized_mask == TOF_BOARD_ALL_SENSORS_MASK);
  CHECK(snapshot.valid_mask == TOF_BOARD_ALL_SENSORS_MASK);
  CHECK(snapshot.unavailable_mask == 0U);
  CHECK((snapshot.blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_FRONT_CENTER)) != 0U);
  CHECK((snapshot.blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_LEFT_SIDE)) != 0U);
  CHECK((active_inhibits & ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT) != 0U);
  CHECK((active_inhibits & ROBOT_MOTION_INHIBIT_OBSTACLE_SENSOR) == 0U);
  CHECK((cleared_faults & ROBOT_FAULT_OBSTACLE_SENSOR) != 0U);
  return 0;
}

/** @brief 验证 50 mm 保持阻挡、51 mm 解除，且正侧向不冒充前方阻挡。 */
static int TestBoundaryRelease(void)
{
  ObstacleSnapshot snapshot;

  fake_samples[TOF_BOARD_SENSOR_FRONT_CENTER].distance_mm = 51U;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK((snapshot.blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_FRONT_CENTER)) == 0U);
  CHECK((snapshot.blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_LEFT_SIDE)) != 0U);
  CHECK((active_inhibits & ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT) == 0U);
  return 0;
}

/** @brief 验证左前或右前的斜向视场也属于下位机前方停车扇区。 */
static int TestAngledFrontCoverage(void)
{
  ObstacleSnapshot snapshot;

  fake_samples[TOF_BOARD_SENSOR_LEFT_FRONT].distance_mm = 50U;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK((snapshot.blocked_mask &
         TOF_BOARD_SENSOR_MASK(TOF_BOARD_SENSOR_LEFT_FRONT)) != 0U);
  CHECK((active_inhibits & ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT) != 0U);

  fake_samples[TOF_BOARD_SENSOR_LEFT_FRONT].distance_mm = 51U;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK((active_inhibits & ROBOT_MOTION_INHIBIT_OBSTACLE_FRONT) == 0U);
  return 0;
}

/** @brief 无效量测保留原始值但不可导航使用，不因光学状态反复重启。 */
static int TestInvalidMeasurement(void)
{
  ObstacleSnapshot snapshot;
  fake_now_ms = 200U;
  fake_samples[TOF_BOARD_SENSOR_FRONT_CENTER] =
    (TofSample){.distance_mm = 516U, .range_status = 4U, .valid = false};
  fake_samples[TOF_BOARD_SENSOR_LEFT_SIDE].valid = false;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.unavailable_mask == 5U);
  CHECK(snapshot.distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER] == 516U);
  CHECK(snapshot.range_status[TOF_BOARD_SENSOR_FRONT_CENTER] == 4U);
  CHECK(snapshot.status[TOF_BOARD_SENSOR_FRONT_CENTER] == TOF_STATUS_OK);
  CHECK((snapshot.valid_mask & 5U) == 0U);
  fake_now_ms = 400U;
  RunOneTaskCycle();
  CHECK(start_count[TOF_BOARD_SENSOR_FRONT_CENTER] == 1U);
  fake_samples[TOF_BOARD_SENSOR_LEFT_SIDE].valid = true;
  fake_samples[TOF_BOARD_SENSOR_FRONT_CENTER].range_status = 0U;
  fake_samples[TOF_BOARD_SENSOR_FRONT_CENTER].valid = true;
  fake_now_ms = 410U;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.unavailable_mask == 0U);
  return 0;
}

/** @brief 出数停滞及重启后从未出数均须恢复；退避期间不影响其他四路。 */
static int TestNotReadyRecovery(void)
{
  ObstacleSnapshot snapshot;
  const TofBoardSensor sensor = TOF_BOARD_SENSOR_FRONT_CENTER;
  fake_read_status[sensor] = TOF_STATUS_NOT_READY;
  fake_now_ms = 559U; /* 最近完整量测 410 ms，尚未超时。 */
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.initialized_mask == TOF_BOARD_ALL_SENSORS_MASK);
  fake_now_ms = 560U;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.status[sensor] == TOF_STATUS_TIMEOUT);
  CHECK(snapshot.front_center_recovery_reason == 1U);
  CHECK(snapshot.front_center_start_count == 1U);
  CHECK(snapshot.front_center_max_poll_gap_ms == 200U); /* Includes earlier 200 ms test interval. */
  CHECK(snapshot.unavailable_mask == TOF_BOARD_SENSOR_MASK(sensor));
  CHECK(snapshot.valid_mask == (TOF_BOARD_ALL_SENSORS_MASK & ~TOF_BOARD_SENSOR_MASK(sensor)));
  fake_now_ms = 1059U;
  RunOneTaskCycle();
  CHECK(start_count[sensor] == 1U);
  fake_now_ms = 1060U;
  RunOneTaskCycle();
  CHECK(start_count[sensor] == 2U);
  fake_now_ms = 1210U; /* 重启成功但从未出数，同样超时。 */
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.status[sensor] == TOF_STATUS_TIMEOUT);
  fake_read_status[sensor] = TOF_STATUS_OK;
  fake_now_ms = 1710U;
  RunOneTaskCycle();
  CHECK(start_count[sensor] == 3U);
  CHECK(start_count[TOF_BOARD_SENSOR_LEFT_SIDE] == 1U);
  CHECK(Obstacle_GetSnapshot(&snapshot));
  CHECK(snapshot.valid_mask == TOF_BOARD_ALL_SENSORS_MASK);
  CHECK(snapshot.unavailable_mask == 0U);
  CHECK((raised_faults & ROBOT_FAULT_OBSTACLE_SENSOR) == 0U);
  return 0;
}

/** @brief 运行五路 ToF 避障服务主机回归测试。 */
static int TestSlowRecoveryDoesNotStopOtherSensors(void)
{
  ObstacleSnapshot s;
  fake_read_status[TOF_BOARD_SENSOR_LEFT_SIDE] = TOF_STATUS_BUS_ERROR;
  for (unsigned i = 0; i < 3U; ++i) { fake_now_ms += 10U; RunOneTaskCycle(); }
  slow_start = true;
  fake_now_ms += 500U;
  RunOneTaskCycle();
  CHECK(slow_start_healthy);
  CHECK(Obstacle_GetSnapshot(&s));
  CHECK((s.valid_mask & 0x1EU) == 0x1EU);
  CHECK(s.unavailable_mask == 1U);
  CHECK(s.front_center_start_count == 3U); /* Healthy center must not restart. */
  CHECK(s.front_center_max_poll_gap_ms < 979U);
  return 0;
}

static int TestTimestampWrap(void)
{
  ObstacleSnapshot s;
  const TofBoardSensor sensor = TOF_BOARD_SENSOR_FRONT_CENTER;
  slow_start = false;
  fake_read_status[sensor] = TOF_STATUS_OK;
  fake_now_ms = UINT32_MAX - 100U;
  RunOneTaskCycle();
  const uint32_t attempts = start_count[sensor];
  fake_read_status[sensor] = TOF_STATUS_NOT_READY;
  fake_now_ms = 48U; /* 149 ms after last result, across wrap. */
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&s));
  CHECK((s.valid_mask & 4U) != 0U);
  fake_now_ms = 49U;
  RunOneTaskCycle();
  CHECK(Obstacle_GetSnapshot(&s));
  CHECK(s.status[sensor] == TOF_STATUS_TIMEOUT && (s.unavailable_mask & 4U));
  fake_now_ms = 548U;
  RunOneTaskCycle();
  CHECK(start_count[sensor] == attempts);
  fake_now_ms = 549U;
  fake_read_status[sensor] = TOF_STATUS_OK;
  RunOneTaskCycle();
  CHECK(start_count[sensor] == attempts + 1U);
  CHECK(Obstacle_GetSnapshot(&s));
  CHECK((s.valid_mask & 4U) != 0U);
  return 0;
}

static int TestCenterInitializationOwnsDevice(void)
{
  slow_start = false;
  fake_read_status[TOF_BOARD_SENSOR_LEFT_SIDE] = TOF_STATUS_OK;
  fake_now_ms += 1000U;
  RunOneTaskCycle(); /* Let the side recover first, so all other sensors are healthy. */
  fake_read_status[TOF_BOARD_SENSOR_FRONT_CENTER] = TOF_STATUS_BUS_ERROR;
  for (unsigned i = 0; i < 3U; ++i) { fake_now_ms += 10U; RunOneTaskCycle(); }
  slow_sensor = TOF_BOARD_SENSOR_FRONT_CENTER;
  slow_start = true;
  fake_now_ms += 500U;
  RunOneTaskCycle();
  CHECK(slow_start_healthy);
  CHECK(!ownership_violation); /* Neither read nor trace-copy while worker owns L1X. */
  slow_start = false;
  fake_read_status[TOF_BOARD_SENSOR_FRONT_CENTER] = TOF_STATUS_OK;
  fake_now_ms += 1000U;
  RunOneTaskCycle();
  return 0;
}

int main(void)
{
  CHECK(!Obstacle_GetSnapshot(NULL));
  CHECK(TestConfigValidation() == 0);
  CHECK(TestBlockedSnapshot() == 0);
  CHECK(TestBoundaryRelease() == 0);
  CHECK(TestAngledFrontCoverage() == 0);
  CHECK(TestInvalidMeasurement() == 0);
  CHECK(TestNotReadyRecovery() == 0);
  CHECK(TestSlowRecoveryDoesNotStopOtherSensors() == 0);
  CHECK(TestCenterInitializationOwnsDevice() == 0);
  CHECK(TestTimestampWrap() == 0);
  puts("obstacle_service_test: PASS");
  return 0;
}
