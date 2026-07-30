#ifndef RZ7889_H
#define RZ7889_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RZ7889_DUTY_MAX 10000U

typedef enum
{
  RZ7889_STOP_COAST = 0,
  RZ7889_STOP_BRAKE
} Rz7889StopMode;

typedef struct
{
  uint16_t fi_duty;
  uint16_t bi_duty;
} Rz7889InputDuty;

typedef bool (*Rz7889WriteInputs)(void *context,
                                  uint16_t fi_duty,
                                  uint16_t bi_duty);

typedef struct
{
  Rz7889WriteInputs write_inputs;
  void *context;
  bool direction_inverted;
} Rz7889;

/*
 * Convert a signed normalized command into the two RZ7889 inputs.
 * Positive is FI PWM, negative is BI PWM, and the accepted range is
 * [-RZ7889_DUTY_MAX, RZ7889_DUTY_MAX].
 */
bool Rz7889_ComputeInputs(int16_t signed_duty,
                          bool direction_inverted,
                          Rz7889StopMode zero_mode,
                          Rz7889InputDuty *inputs);

bool Rz7889_Init(Rz7889 *device,
                 Rz7889WriteInputs write_inputs,
                 void *context,
                 bool direction_inverted);
bool Rz7889_SetDuty(Rz7889 *device, int16_t signed_duty);
bool Rz7889_Stop(Rz7889 *device, Rz7889StopMode mode);

#ifdef __cplusplus
}
#endif

#endif /* RZ7889_H */
