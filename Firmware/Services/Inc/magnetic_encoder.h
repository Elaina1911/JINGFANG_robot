#ifndef MAGNETIC_ENCODER_H
#define MAGNETIC_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#include "mt6701_board.h"
#include "wheel_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  bool left_direction_inverted;
  bool right_direction_inverted;
} MagneticEncoderConfig;

typedef struct
{
  uint32_t sequence;
  uint32_t published_time_ms;
  uint32_t valid_mask;
  Mt6701Snapshot wheel[MT6701_BOARD_WHEEL_COUNT];
} MagneticEncoderSnapshot;

bool MagneticEncoder_Start(const MagneticEncoderConfig *config);
void MagneticEncoder_Update(uint32_t now_ms);
bool MagneticEncoder_GetSnapshot(MagneticEncoderSnapshot *snapshot);
bool MagneticEncoder_GetWheelSpeedFeedback(
  WheelSpeedFeedbackSnapshot *feedback);

#ifdef __cplusplus
}
#endif

#endif /* MAGNETIC_ENCODER_H */
