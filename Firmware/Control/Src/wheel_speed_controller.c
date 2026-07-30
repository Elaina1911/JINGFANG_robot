#include "wheel_speed_controller.h"

#include <limits.h>
#include <stddef.h>

static bool WheelSpeedController_ConfigValid(
  const WheelSpeedControllerConfig *config)
{
  if ((config == NULL) || (config->feedback_timeout_ms == 0U))
  {
    return false;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    const IncrementalPidConfig *pid = &config->pid[index];

    if ((pid->output_min > pid->output_max) ||
        (pid->output_min < (int32_t)INT16_MIN) ||
        (pid->output_max > (int32_t)INT16_MAX))
    {
      return false;
    }
  }

  return true;
}

static void WheelSpeedController_ZeroOutput(WheelSpeedControllerOutput *output)
{
  if (output == NULL)
  {
    return;
  }

  output->feedback_valid = false;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    output->duty[index] = 0;
    output->measured_rpm_milli[index] = 0;
    output->source[index] = WHEEL_SPEED_FEEDBACK_SOURCE_NONE;
  }
}

bool WheelSpeedController_Init(WheelSpeedController *controller,
                               const WheelSpeedControllerConfig *config)
{
  if ((controller == NULL) || !WheelSpeedController_ConfigValid(config))
  {
    return false;
  }

  controller->config = *config;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    if (!IncrementalPid_Init(&controller->pid[index],
                             &config->pid[index]))
    {
      return false;
    }
  }
  controller->initialized = true;
  return true;
}

void WheelSpeedController_Reset(WheelSpeedController *controller)
{
  if (controller == NULL)
  {
    return;
  }

  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    IncrementalPid_Reset(&controller->pid[index], 0);
  }
}

bool WheelSpeedController_Update(WheelSpeedController *controller,
                                 const WheelSpeedSetpoint *setpoint,
                                 const WheelSpeedFeedbackSnapshot *feedback,
                                 uint32_t now_ms,
                                 WheelSpeedControllerOutput *output)
{
  if ((controller == NULL) || (setpoint == NULL) ||
      (feedback == NULL) || (output == NULL) ||
      !controller->initialized)
  {
    return false;
  }

  WheelSpeedController_ZeroOutput(output);
  if (((feedback->valid_mask & WHEEL_ID_ALL_MASK) != WHEEL_ID_ALL_MASK) ||
      ((uint32_t)(now_ms - feedback->sample_time_ms) >=
       controller->config.feedback_timeout_ms))
  {
    WheelSpeedController_Reset(controller);
    return false;
  }

  output->feedback_valid = true;
  for (uint32_t index = 0U; index < (uint32_t)WHEEL_ID_COUNT; ++index)
  {
    int32_t duty;

    if (!IncrementalPid_Update(&controller->pid[index],
                               setpoint->rpm_milli[index],
                               feedback->rpm_milli[index],
                               &duty))
    {
      WheelSpeedController_Reset(controller);
      WheelSpeedController_ZeroOutput(output);
      return false;
    }

    output->duty[index] = (int16_t)duty;
    output->measured_rpm_milli[index] = feedback->rpm_milli[index];
    output->source[index] = feedback->source[index];
  }

  return true;
}
