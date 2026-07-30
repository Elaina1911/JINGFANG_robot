#include "incremental_pid.h"

#include <limits.h>
#include <stddef.h>

static int32_t IncrementalPid_ClampInt64(int64_t value)
{
  if (value > (int64_t)INT32_MAX)
  {
    return INT32_MAX;
  }
  if (value < (int64_t)INT32_MIN)
  {
    return INT32_MIN;
  }
  return (int32_t)value;
}

static int32_t IncrementalPid_ClampOutput(const IncrementalPidConfig *config,
                                          int64_t value)
{
  if (value > (int64_t)config->output_max)
  {
    return config->output_max;
  }
  if (value < (int64_t)config->output_min)
  {
    return config->output_min;
  }
  return IncrementalPid_ClampInt64(value);
}

bool IncrementalPid_Init(IncrementalPid *pid,
                         const IncrementalPidConfig *config)
{
  if ((pid == NULL) || (config == NULL) ||
      (config->output_min > config->output_max))
  {
    return false;
  }

  pid->config = *config;
  IncrementalPid_Reset(pid, 0);
  return true;
}

void IncrementalPid_Reset(IncrementalPid *pid, int32_t output)
{
  if (pid == NULL)
  {
    return;
  }

  pid->previous_error = 0;
  pid->previous_previous_error = 0;
  pid->output = IncrementalPid_ClampOutput(&pid->config, output);
  pid->initialized = true;
}

bool IncrementalPid_Update(IncrementalPid *pid,
                           int32_t setpoint,
                           int32_t feedback,
                           int32_t *output)
{
  int64_t error;
  int64_t delta;
  int64_t next_output;

  if ((pid == NULL) || (output == NULL) || !pid->initialized)
  {
    return false;
  }

  error = (int64_t)setpoint - feedback;
  delta = ((int64_t)pid->config.kp *
           (error - pid->previous_error)) +
          ((int64_t)pid->config.ki * error) +
          ((int64_t)pid->config.kd *
           (error - (2LL * pid->previous_error) +
            pid->previous_previous_error));
  delta /= INCREMENTAL_PID_GAIN_SCALE;

  next_output = (int64_t)pid->output + delta;
  pid->output = IncrementalPid_ClampOutput(&pid->config, next_output);
  pid->previous_previous_error = pid->previous_error;
  pid->previous_error = IncrementalPid_ClampInt64(error);
  *output = pid->output;
  return true;
}
