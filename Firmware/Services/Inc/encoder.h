#ifndef ENCODER_H
#define ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "encoder_board.h"
#include "wheel_feedback.h"

typedef struct
{
  uint16_t counts_per_revolution;
  uint32_t stop_timeout_ms;
  uint8_t window_min_counts;
  bool left_direction_inverted;
  bool right_direction_inverted;
} EncoderConfig;

typedef struct
{
  uint32_t sequence;
  uint32_t published_time_ms;
  int32_t count[ENCODER_BOARD_WHEEL_COUNT];
  int32_t rpm_milli[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t edge_count[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t last_edge_time_ms[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t last_edge_period_ms[ENCODER_BOARD_WHEEL_COUNT];
  uint32_t invalid_transition_count[ENCODER_BOARD_WHEEL_COUNT];
  uint8_t phase_state[ENCODER_BOARD_WHEEL_COUNT];
} EncoderSnapshot;

bool Encoder_Start(const EncoderConfig *config);
void Encoder_Update(uint32_t now_ms);
bool Encoder_GetSnapshot(EncoderSnapshot *snapshot);
bool Encoder_GetWheelSpeedFeedback(WheelSpeedFeedbackSnapshot *feedback);

#endif /* ENCODER_H */
