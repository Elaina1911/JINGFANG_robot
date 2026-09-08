/**
 * @file encoder.c
 * @brief AB 相霍尔编码器服务：板级采样、12 极对计数测速和快照发布。
 *
 * 该服务只在 APP_WHEEL_FEEDBACK_SOURCE=APP_WHEEL_FEEDBACK_AB_HALL 时参与底盘反馈；
 * 与 MT6701 服务共享
 * WheelSpeedFeedbackSnapshot 接口，但不同时驱动两种编码器。每圈计数、方向反相
 * 和低速测速窗口由配置注入；电机轴霍尔的每车轮计数需包含减速比，AB
 * 引脚绑定留在 EncoderBoard。
 */
#include "encoder.h"

#include <stddef.h>
#include <string.h>

#include "cmsis_os2.h"
#include "main.h"
#include "robot_state.h"
#include "wheel_feedback.h"
#include "wheel_speed_estimator.h"

_Static_assert((uint32_t)WHEEL_ID_LEFT ==
               (uint32_t)ENCODER_BOARD_WHEEL_LEFT,
               "left wheel index mismatch");
_Static_assert((uint32_t)WHEEL_ID_RIGHT ==
               (uint32_t)ENCODER_BOARD_WHEEL_RIGHT,
               "right wheel index mismatch");
_Static_assert((uint32_t)WHEEL_ID_COUNT ==
               (uint32_t)ENCODER_BOARD_WHEEL_COUNT,
               "wheel count mismatch");

typedef struct
{
  /** 左右轮独立的累计计数到 milli-rpm 估算器。 */
  WheelSpeedEstimator estimator[ENCODER_BOARD_WHEEL_COUNT];
  /** 运行时复制的每圈计数、超时和方向反相配置。 */
  EncoderConfig config;
  /** 板级采样与快照 mutex 已成功启动。 */
  bool started;
} EncoderContext;

/** AB 编码器服务上下文；采样由 EncoderBoard ISR 完成。 */
static EncoderContext encoder_context;
/** 已发布的诊断快照，读取时由 mutex 保护。 */
static EncoderSnapshot encoder_snapshot;
/** 快照发布序号，每次 Encoder_Update 成功发布递增。 */
static uint32_t encoder_snapshot_sequence;
/** 保护 encoder_snapshot 的互斥量。 */
static osMutexId_t encoder_snapshot_mutex;

/** @brief 校验包含减速比的每车轮计数、停车超时和测速窗口参数。 */
static bool Encoder_ConfigValid(const EncoderConfig *config)
{
  return (config != NULL) &&
         (config->counts_per_revolution != 0U) &&
         (config->stop_timeout_ms != 0U) &&
         (config->window_min_counts != 0U);
}

/** @brief 在 mutex 保护下发布左右轮计数/速度快照并递增 sequence。 */
static void Encoder_Publish(const EncoderSnapshot *snapshot)
{
  if (osMutexAcquire(encoder_snapshot_mutex, osWaitForever) != osOK)
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    return;
  }

  encoder_snapshot = *snapshot;
  encoder_snapshot.sequence = ++encoder_snapshot_sequence;
  (void)osMutexRelease(encoder_snapshot_mutex);
}

/**
 * @brief 初始化两路 AB 解码器、测速估计器和快照 mutex。
 * @return 已启动或成功建立底层采样资源时返回 true。
 */
bool Encoder_Start(const EncoderConfig *config)
{
  static const osMutexAttr_t snapshot_mutex_attributes = {
    .name = "encoderSnapshot",
    .attr_bits = osMutexPrioInherit
  };
  EncoderBoardConfig board_config;
  WheelSpeedEstimatorConfig estimator_config;

  if (encoder_context.started)
  {
    return true;
  }
  if (!Encoder_ConfigValid(config))
  {
    return false;
  }

  (void)memset(&encoder_context, 0, sizeof(encoder_context));
  encoder_context.config = *config;

  estimator_config.counts_per_revolution =
    config->counts_per_revolution;
  estimator_config.stop_timeout_ms = config->stop_timeout_ms;
  estimator_config.window_min_counts = config->window_min_counts;
  for (uint32_t index = 0U;
       index < (uint32_t)ENCODER_BOARD_WHEEL_COUNT;
       ++index)
  {
    if (!WheelSpeedEstimator_Init(&encoder_context.estimator[index],
                                  &estimator_config))
    {
      return false;
    }
  }

  encoder_snapshot = (EncoderSnapshot){0};
  encoder_snapshot_sequence = 0U;
  encoder_snapshot_mutex = osMutexNew(&snapshot_mutex_attributes);
  if (encoder_snapshot_mutex == NULL)
  {
    return false;
  }

  board_config.left_direction_inverted =
    config->left_direction_inverted;
  board_config.right_direction_inverted =
    config->right_direction_inverted;
  if (!EncoderBoard_Init(&board_config))
  {
    (void)osMutexDelete(encoder_snapshot_mutex);
    encoder_snapshot_mutex = NULL;
    return false;
  }

  encoder_context.started = true;
  return true;
}

/**
 * @brief 读取板级 AB 计数快照，执行两路测速并发布统一轮反馈。
 * @note 编码器计数和边沿时间来自中断/定时器，测速计算在任务上下文完成。
 */
void Encoder_Update(uint32_t now_ms)
{
  EncoderBoardSnapshot board_snapshot;
  EncoderSnapshot snapshot = {0};

  if (!encoder_context.started)
  {
    return;
  }
  if (!EncoderBoard_GetSnapshot(&board_snapshot, now_ms))
  {
    RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
    return;
  }

  snapshot.published_time_ms = now_ms;
  for (uint32_t index = 0U;
       index < (uint32_t)ENCODER_BOARD_WHEEL_COUNT;
       ++index)
  {
    WheelSpeedEstimatorInput input = {
      .count = board_snapshot.count[index],
      .edge_count = board_snapshot.edge_count[index],
      .last_delta = board_snapshot.last_delta[index],
      .last_edge_time_ms = board_snapshot.last_edge_time_ms[index],
      .last_edge_period_ms = board_snapshot.last_edge_period_ms[index]
    };
    WheelSpeedEstimate estimate;

    if (!WheelSpeedEstimator_Update(&encoder_context.estimator[index],
                                    &input, now_ms, &estimate))
    {
      RobotState_RaiseFault(ROBOT_FAULT_INTERNAL);
      return;
    }

    snapshot.count[index] = estimate.total_count;
    snapshot.rpm_milli[index] = estimate.rpm_milli;
    snapshot.edge_count[index] = board_snapshot.edge_count[index];
    snapshot.last_edge_time_ms[index] =
      board_snapshot.last_edge_time_ms[index];
    snapshot.last_edge_period_ms[index] =
      board_snapshot.last_edge_period_ms[index];
    snapshot.invalid_transition_count[index] =
      board_snapshot.invalid_transition_count[index];
    snapshot.phase_state[index] = board_snapshot.phase_state[index];
  }

  Encoder_Publish(&snapshot);
}

/** @brief 非阻塞复制最近一次 AB 编码器服务快照。 */
bool Encoder_GetSnapshot(EncoderSnapshot *snapshot)
{
  if ((snapshot == NULL) || !encoder_context.started ||
      (encoder_snapshot_mutex == NULL) || (__get_IPSR() != 0U))
  {
    return false;
  }

  if (osMutexAcquire(encoder_snapshot_mutex, 0U) != osOK)
  {
    return false;
  }

  *snapshot = encoder_snapshot;
  (void)osMutexRelease(encoder_snapshot_mutex);
  return true;
}

/** @brief 将 AB 快照适配为底盘控制器统一的轮速反馈结构。 */
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *feedback)
{
  EncoderSnapshot snapshot;

  if ((feedback == NULL) || !Encoder_GetSnapshot(&snapshot))
  {
    return false;
  }

  (void)memset(feedback, 0, sizeof(*feedback));
  feedback->sequence = snapshot.sequence;
  feedback->sample_time_ms = snapshot.published_time_ms;
  if (snapshot.sequence != 0U)
  {
    feedback->valid_mask = WHEEL_ID_ALL_MASK;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    feedback->source[index] = WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL;
    feedback->rpm_milli[index] = snapshot.rpm_milli[index];
    feedback->position_count[index] = snapshot.count[index];
  }

  return true;
}
