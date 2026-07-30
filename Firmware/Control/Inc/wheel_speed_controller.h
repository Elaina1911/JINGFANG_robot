#ifndef WHEEL_SPEED_CONTROLLER_H
#define WHEEL_SPEED_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "incremental_pid.h"
#include "wheel_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  IncrementalPidConfig pid[WHEEL_ID_COUNT];
  uint32_t feedback_timeout_ms;
} WheelSpeedControllerConfig;

typedef struct
{
  int32_t rpm_milli[WHEEL_ID_COUNT];
} WheelSpeedSetpoint;

typedef struct
{
  int16_t duty[WHEEL_ID_COUNT];
  int32_t measured_rpm_milli[WHEEL_ID_COUNT];
  WheelSpeedFeedbackSource source[WHEEL_ID_COUNT];
  bool feedback_valid;
} WheelSpeedControllerOutput;

typedef struct
{
  WheelSpeedControllerConfig config;
  IncrementalPid pid[WHEEL_ID_COUNT];
  bool initialized;
} WheelSpeedController;

bool WheelSpeedController_Init(WheelSpeedController *controller,
                               const WheelSpeedControllerConfig *config);
void WheelSpeedController_Reset(WheelSpeedController *controller);
bool WheelSpeedController_Update(WheelSpeedController *controller,
                                 const WheelSpeedSetpoint *setpoint,
                                 const WheelSpeedFeedbackSnapshot *feedback,
                                 uint32_t now_ms,
                                 WheelSpeedControllerOutput *output);

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_SPEED_CONTROLLER_H */
