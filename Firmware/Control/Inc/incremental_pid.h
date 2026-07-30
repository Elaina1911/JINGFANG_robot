#ifndef INCREMENTAL_PID_H
#define INCREMENTAL_PID_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define INCREMENTAL_PID_GAIN_SCALE 10000

typedef struct
{
  int32_t kp;
  int32_t ki;
  int32_t kd;
  int32_t output_min;
  int32_t output_max;
} IncrementalPidConfig;

typedef struct
{
  IncrementalPidConfig config;
  int32_t previous_error;
  int32_t previous_previous_error;
  int32_t output;
  bool initialized;
} IncrementalPid;

bool IncrementalPid_Init(IncrementalPid *pid,
                         const IncrementalPidConfig *config);
void IncrementalPid_Reset(IncrementalPid *pid, int32_t output);
bool IncrementalPid_Update(IncrementalPid *pid,
                           int32_t setpoint,
                           int32_t feedback,
                           int32_t *output);

#ifdef __cplusplus
}
#endif

#endif /* INCREMENTAL_PID_H */
