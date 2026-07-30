#ifndef WHEEL_FEEDBACK_H
#define WHEEL_FEEDBACK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  WHEEL_ID_LEFT = 0,
  WHEEL_ID_RIGHT,
  WHEEL_ID_COUNT
} WheelId;

#define WHEEL_ID_MASK(wheel) (1UL << (uint32_t)(wheel))
#define WHEEL_ID_ALL_MASK (WHEEL_ID_MASK(WHEEL_ID_LEFT) | \
                           WHEEL_ID_MASK(WHEEL_ID_RIGHT))

typedef enum
{
  WHEEL_SPEED_FEEDBACK_SOURCE_NONE = 0,
  WHEEL_SPEED_FEEDBACK_SOURCE_AB_HALL,
  WHEEL_SPEED_FEEDBACK_SOURCE_MAGNETIC
} WheelSpeedFeedbackSource;

typedef struct
{
  uint32_t sequence;
  uint32_t sample_time_ms;
  uint32_t valid_mask;
  WheelSpeedFeedbackSource source[WHEEL_ID_COUNT];
  int32_t rpm_milli[WHEEL_ID_COUNT];
  int32_t position_count[WHEEL_ID_COUNT];
} WheelSpeedFeedbackSnapshot;

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_FEEDBACK_H */
