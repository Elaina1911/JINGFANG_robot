/**
 * @file magnetic_encoder.c
 * @brief 双 MT6701 磁编码器服务：SPI 采样、解圈和统一轮反馈发布。
 *
 * 该服务只在 APP_WHEEL_FEEDBACK_SOURCE=APP_WHEEL_FEEDBACK_MT6701 时参与底盘反馈，
 * 与 AB 霍尔服务二选一；
 * 两个 MT6701 的 SPI/片选绑定位于 Mt6701Board，服务层只处理快照生命周期。
 */
#include "magnetic_encoder.h"

#include <stddef.h>
#include <string.h>

#include "cmsis_os2.h"
#include "main.h"
#include "robot_state.h"

_Static_assert((uint32_t)WHEEL_ID_LEFT ==
               (uint32_t)MT6701_BOARD_WHEEL_LEFT,
               "left wheel index mismatch");
_Static_assert((uint32_t)WHEEL_ID_RIGHT ==
               (uint32_t)MT6701_BOARD_WHEEL_RIGHT,
               "right wheel index mismatch");
_Static_assert((uint32_t)WHEEL_ID_COUNT ==
               (uint32_t)MT6701_BOARD_WHEEL_COUNT,
               "wheel count mismatch");

typedef struct
{
  /** SPI 板级资源和快照发布链路是否已经启动。 */
  bool started;
} MagneticEncoderContext;

/** MT6701 服务生命周期状态。 */
static MagneticEncoderContext magnetic_encoder_context;
/** 已发布的双轮角度/位置/速度快照。 */
static MagneticEncoderSnapshot magnetic_encoder_snapshot;
/** 快照发布序号，每次读取周期递增。 */
static uint32_t magnetic_encoder_snapshot_sequence;
/** 保护 magnetic_encoder_snapshot 的互斥量。 */
static osMutexId_t magnetic_encoder_snapshot_mutex;

/** @brief 在 mutex 保护下发布两路 MT6701 快照并递增 sequence。 */
static void MagneticEncoder_Publish(
  const MagneticEncoderSnapshot *snapshot)
{
  if (osMutexAcquire(magnetic_encoder_snapshot_mutex,
                     osWaitForever) != osOK)
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    return;
  }

  magnetic_encoder_snapshot = *snapshot;
  magnetic_encoder_snapshot.sequence =
    ++magnetic_encoder_snapshot_sequence;
  (void)osMutexRelease(magnetic_encoder_snapshot_mutex);
}

/** @brief 初始化两路 SPI 磁编码器板级绑定和快照 mutex。 */
bool MagneticEncoder_Start(const MagneticEncoderConfig *config)
{
  static const osMutexAttr_t snapshot_mutex_attributes = {
    .name = "magEncoderSnapshot",
    .attr_bits = osMutexPrioInherit
  };
  Mt6701BoardConfig board_config;

  if (magnetic_encoder_context.started)
  {
    return true;
  }
  if (config == NULL)
  {
    return false;
  }

  (void)memset(&magnetic_encoder_context, 0,
               sizeof(magnetic_encoder_context));
  (void)memset(&magnetic_encoder_snapshot, 0,
               sizeof(magnetic_encoder_snapshot));
  magnetic_encoder_snapshot_sequence = 0U;
  magnetic_encoder_snapshot_mutex =
    osMutexNew(&snapshot_mutex_attributes);
  if (magnetic_encoder_snapshot_mutex == NULL)
  {
    return false;
  }

  board_config.left_direction_inverted =
    config->left_direction_inverted;
  board_config.right_direction_inverted =
    config->right_direction_inverted;
  if (!Mt6701Board_Init(&board_config))
  {
    (void)osMutexDelete(magnetic_encoder_snapshot_mutex);
    magnetic_encoder_snapshot_mutex = NULL;
    return false;
  }

  magnetic_encoder_context.started = true;
  return true;
}

/** @brief 读取两路 MT6701 解圈快照并发布统一的轮位置/速度状态。 */
void MagneticEncoder_Update(uint32_t now_ms)
{
  Mt6701BoardSnapshot board_snapshot;
  MagneticEncoderSnapshot snapshot = {0};

  if (!magnetic_encoder_context.started)
  {
    return;
  }
  if (!Mt6701Board_Update(now_ms, &board_snapshot))
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    return;
  }

  snapshot.published_time_ms = now_ms;
  snapshot.valid_mask = board_snapshot.valid_mask;
  for (uint32_t index = 0U;
       index < (uint32_t)MT6701_BOARD_WHEEL_COUNT;
       ++index)
  {
    snapshot.wheel[index] = board_snapshot.wheel[index];
  }

  MagneticEncoder_Publish(&snapshot);
}

/** @brief 非阻塞读取最近一次磁编码器服务快照。 */
bool MagneticEncoder_GetSnapshot(MagneticEncoderSnapshot *snapshot)
{
  if ((snapshot == NULL) || !magnetic_encoder_context.started ||
      (magnetic_encoder_snapshot_mutex == NULL) || (__get_IPSR() != 0U))
  {
    return false;
  }

  if (osMutexAcquire(magnetic_encoder_snapshot_mutex, 0U) != osOK)
  {
    return false;
  }

  *snapshot = magnetic_encoder_snapshot;
  (void)osMutexRelease(magnetic_encoder_snapshot_mutex);
  return true;
}

/** @brief 将 MT6701 快照适配为底盘控制器统一的轮速反馈结构。 */
bool MagneticEncoder_GetWheelSpeedFeedback(
  WheelSpeedFeedbackSnapshot *feedback)
{
  MagneticEncoderSnapshot snapshot;

  if ((feedback == NULL) || !MagneticEncoder_GetSnapshot(&snapshot))
  {
    return false;
  }

  (void)memset(feedback, 0, sizeof(*feedback));
  feedback->sequence = snapshot.sequence;
  feedback->sample_time_ms = snapshot.published_time_ms;
  feedback->valid_mask = snapshot.valid_mask;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    feedback->source[index] = WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC;
    feedback->rpm_milli[index] = snapshot.wheel[index].rpm_milli;
    feedback->position_count[index] =
      snapshot.wheel[index].position_count;
  }

  return true;
}
