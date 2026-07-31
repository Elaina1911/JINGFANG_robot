/**
 * @file magnetic_encoder_service_test.c
 * @brief MT6701 磁编码器服务的主机测试。
 *
 * 通过板级 SPI 快照桩隔离真实 SPI/GPIO，验证服务层初始化幂等性、双路有效
 * 位透传、快照序号、位置/速度映射以及单次板级失败时的故障上报边界。
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "magnetic_encoder.h"
#include "mt6701_board.h"
#include "robot_state.h"

/** @brief 测试断言失败时打印具体条件。 */
#define CHECK(condition)                                                        \
  do                                                                            \
  {                                                                             \
    if (!(condition))                                                             \
    {                                                                           \
      fprintf(stderr, "CHECK failed: %s (%s:%d)\n", #condition,              \
              __FILE__, __LINE__);                                             \
      return 1;                                                                 \
    }                                                                           \
  } while (0)

static Mt6701BoardSnapshot board_snapshot;
static Mt6701BoardConfig board_config;
static uint32_t board_init_count;
static bool board_update_ok = true;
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

/** @brief 模拟两路 SPI 编码器初始化，并记录方向反相配置。 */
bool Mt6701Board_Init(const Mt6701BoardConfig *config)
{
  if (config == NULL)
  {
    return false;
  }
  board_config = *config;
  board_init_count++;
  return true;
}

/** @brief 返回测试用双路 MT6701 快照，或模拟一次板级更新失败。 */
bool Mt6701Board_Update(uint32_t now_ms, Mt6701BoardSnapshot *snapshot)
{
  if (!board_update_ok || (snapshot == NULL))
  {
    return false;
  }
  *snapshot = board_snapshot;
  snapshot->sample_time_ms = now_ms;
  return true;
}

/** @brief 记录磁编码器服务锁存的内部故障。 */
void RobotState_RaiseFault(RobotFaultMask faults)
{
  raised_faults |= faults;
}

/** @brief 验证空配置被拒绝，合法配置只初始化一次板级资源。 */
static int TestStart(void)
{
  MagneticEncoderConfig config = {
    .left_direction_inverted = true,
    .right_direction_inverted = false
  };

  CHECK(!MagneticEncoder_Start(NULL));
  CHECK(MagneticEncoder_Start(&config));
  CHECK(MagneticEncoder_Start(&config));
  CHECK(board_init_count == 1U);
  CHECK(board_config.left_direction_inverted);
  CHECK(!board_config.right_direction_inverted);
  return 0;
}

/** @brief 验证双路有效位、位置/速度和来源标识完整透传到统一反馈。 */
static int TestSnapshotAndFeedback(void)
{
  MagneticEncoderSnapshot snapshot;
  WheelSpeedFeedbackSnapshot feedback;

  memset(&board_snapshot, 0, sizeof(board_snapshot));
  board_snapshot.valid_mask = WHEEL_ID_MASK(WHEEL_ID_LEFT);
  board_snapshot.wheel[WHEEL_ID_LEFT].valid = true;
  board_snapshot.wheel[WHEEL_ID_LEFT].position_count = 1234;
  board_snapshot.wheel[WHEEL_ID_LEFT].rpm_milli = 5678;
  board_snapshot.wheel[WHEEL_ID_RIGHT].valid = false;
  board_snapshot.wheel[WHEEL_ID_RIGHT].position_count = -9;
  board_snapshot.wheel[WHEEL_ID_RIGHT].rpm_milli = -10;

  MagneticEncoder_Update(250U);
  CHECK(MagneticEncoder_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 1U && snapshot.published_time_ms == 250U);
  CHECK(snapshot.valid_mask == WHEEL_ID_MASK(WHEEL_ID_LEFT));
  CHECK(snapshot.wheel[0].position_count == 1234);
  CHECK(snapshot.wheel[1].position_count == -9);

  CHECK(MagneticEncoder_GetWheelSpeedFeedback(&feedback));
  CHECK(feedback.sequence == 1U && feedback.sample_time_ms == 250U);
  CHECK(feedback.valid_mask == WHEEL_ID_MASK(WHEEL_ID_LEFT));
  CHECK(feedback.source[0] == WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC);
  CHECK(feedback.source[1] == WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC);
  CHECK(feedback.rpm_milli[0] == 5678 && feedback.rpm_milli[1] == -10);
  CHECK(feedback.position_count[0] == 1234 && feedback.position_count[1] == -9);
  return 0;
}

/** @brief 验证板级更新失败会置内部故障且不伪造新快照。 */
static int TestBoardFailure(void)
{
  MagneticEncoderSnapshot snapshot;

  board_update_ok = false;
  MagneticEncoder_Update(300U);
  CHECK(MagneticEncoder_GetSnapshot(&snapshot));
  CHECK(snapshot.sequence == 1U);
  CHECK(snapshot.published_time_ms == 250U);
  CHECK((raised_faults & ROBOT_FAULT_INTERNAL) != 0U);
  return 0;
}

/** @brief 运行 MT6701 磁编码器服务主机回归测试。 */
int main(void)
{
  CHECK(!MagneticEncoder_GetSnapshot(NULL));
  CHECK(TestStart() == 0);
  CHECK(TestSnapshotAndFeedback() == 0);
  CHECK(TestBoardFailure() == 0);
  puts("magnetic_encoder_service_test: PASS");
  return 0;
}
