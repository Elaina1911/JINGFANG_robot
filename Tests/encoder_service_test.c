/**
 * @file encoder_service_test.c
 * @brief AB 霍尔编码器服务的主机测试。
 *
 * 板级 GPIO 采样由可控桩提供，测试只验证服务层配置注入、测速估计、快照
 * 序号和统一轮速反馈适配，不依赖 STM32 GPIO、TIM7 或真实中断。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "encoder.h"
#include "encoder_board.h"
#include "robot_state.h"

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

static EncoderBoardSnapshot board_snapshot;
static EncoderBoardConfig board_config;
static uint32_t board_init_count;
static RobotFaultMask raised_faults;
static int test_mutex_token;

/** @brief 主机 mutex 替身返回一个固定非空句柄。 */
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

/** @brief 模拟板级初始化并记录方向反相配置是否正确传递。 */
bool EncoderBoard_Init(const EncoderBoardConfig *config)
{
  if (config == NULL)
  {
    return false;
  }
  board_config = *config;
  board_init_count++;
  return true;
}

/** @brief 返回测试用的两路 AB 计数/边沿快照。 */
bool EncoderBoard_GetSnapshot(EncoderBoardSnapshot *snapshot)
{
  if (snapshot == NULL)
  {
    return false;
  }
  *snapshot = board_snapshot;
  return true;
}

void EncoderBoard_SampleFromISR(uint32_t now_ms)
{
  (void)now_ms;
}

/** @brief 记录服务发现底层故障的情况。 */
void RobotState_RaiseFault(RobotFaultMask faults)
{
  raised_faults |= faults;
}

/** @brief 验证配置校验会拒绝零计数、零超时和零窗口阈值。 */
static int TestConfigValidation(void)
{
  EncoderConfig config = {
    .counts_per_revolution = 52U,
    .stop_timeout_ms = 1000U,
    .window_min_counts = 2U,
    .left_direction_inverted = true,
    .right_direction_inverted = false
  };

  CHECK(!Encoder_Start(NULL));
  config.counts_per_revolution = 0U;
  CHECK(!Encoder_Start(&config));
  config.counts_per_revolution = 52U;
  config.stop_timeout_ms = 0U;
  CHECK(!Encoder_Start(&config));
  config.stop_timeout_ms = 1000U;
  config.window_min_counts = 0U;
  CHECK(!Encoder_Start(&config));
  return 0;
}

/**
 * @brief 验证首次采样建立基准，后续采样按窗口计数换算 milli-rpm。
 */
static int TestSnapshotAndSpeed(void)
{
  EncoderConfig config = {
    .counts_per_revolution = 52U,
    .stop_timeout_ms = 1000U,
    .window_min_counts = 2U,
    .left_direction_inverted = true,
    .right_direction_inverted = false
  };
  EncoderSnapshot snapshot;
  WheelSpeedFeedbackSnapshot feedback;

  CHECK(Encoder_Start(&config));
  CHECK(Encoder_Start(&config));
  CHECK(board_init_count == 1U);
  CHECK(board_config.left_direction_inverted);
  CHECK(!board_config.right_direction_inverted);
  CHECK(Encoder_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 0U);

  memset(&board_snapshot, 0, sizeof(board_snapshot));
  Encoder_Update(100U);
  CHECK(Encoder_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 1U && snapshot.published_time_ms == 100U);
  CHECK(snapshot.rpm_milli[0] == 0 && snapshot.rpm_milli[1] == 0);

  board_snapshot.count[0] = 2;
  board_snapshot.count[1] = -2;
  board_snapshot.edge_count[0] = 2U;
  board_snapshot.edge_count[1] = 2U;
  board_snapshot.last_delta[0] = 1;
  board_snapshot.last_delta[1] = -1;
  board_snapshot.last_edge_time_ms[0] = 190U;
  board_snapshot.last_edge_time_ms[1] = 190U;
  board_snapshot.last_edge_period_ms[0] = 10U;
  board_snapshot.last_edge_period_ms[1] = 10U;
  board_snapshot.phase_state[0] = 1U;
  board_snapshot.phase_state[1] = 2U;
  Encoder_Update(200U);
  CHECK(Encoder_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 2U);
  CHECK(snapshot.count[0] == 2 && snapshot.count[1] == -2);
  CHECK(snapshot.rpm_milli[0] == 23076);
  CHECK(snapshot.rpm_milli[1] == -23076);
  CHECK(snapshot.phase_state[0] == 1U && snapshot.phase_state[1] == 2U);

  CHECK(Encoder_GetWheelSpeedFeedback(&feedback));
  CHECK(feedback.valid_mask == WHEEL_ID_ALL_MASK);
  CHECK(feedback.source[0] == WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL);
  CHECK(feedback.source[1] == WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL);
  CHECK(feedback.position_count[0] == 2 && feedback.position_count[1] == -2);
  CHECK(feedback.rpm_milli[0] == 23076 && feedback.rpm_milli[1] == -23076);
  return 0;
}

/** @brief 验证超过停止超时后服务将两路速度归零而不丢失位置计数。 */
static int TestStopTimeout(void)
{
  EncoderSnapshot snapshot;

  Encoder_Update(1300U);
  CHECK(Encoder_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 3U);
  CHECK(snapshot.rpm_milli[0] == 0 && snapshot.rpm_milli[1] == 0);
  CHECK(snapshot.count[0] == 2 && snapshot.count[1] == -2);
  CHECK(raised_faults == ROBOT_FAULT_NONE);
  return 0;
}

/** @brief 运行 AB 编码器服务主机回归测试。 */
int main(void)
{
  CHECK(!Encoder_GetSnapshot(NULL));
  CHECK(TestConfigValidation() == 0);
  CHECK(TestSnapshotAndSpeed() == 0);
  CHECK(TestStopTimeout() == 0);
  puts("encoder_service_test: PASS");
  return 0;
}
