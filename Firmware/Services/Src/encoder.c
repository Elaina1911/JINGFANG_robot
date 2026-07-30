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
  WheelSpeedEstimator estimator[ENCODER_BOARD_WHEEL_COUNT];
  EncoderConfig config;
  bool started;
} EncoderContext;

static EncoderContext encoder_context;
static EncoderSnapshot encoder_snapshot;
static uint32_t encoder_snapshot_sequence;
static osMutexId_t encoder_snapshot_mutex;

static bool Encoder_ConfigValid(const EncoderConfig *config)
{
  return (config != NULL) &&
         (config->counts_per_revolution != 0U) &&
         (config->stop_timeout_ms != 0U) &&
         (config->window_min_counts != 0U);
}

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

void Encoder_Update(uint32_t now_ms)
{
  EncoderBoardSnapshot board_snapshot;
  EncoderSnapshot snapshot = {0};

  if (!encoder_context.started)
  {
    return;
  }
  if (!EncoderBoard_GetSnapshot(&board_snapshot))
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
