#include "rz7889.h"

#include <stddef.h>

bool Rz7889_ComputeInputs(int16_t signed_duty,
                          bool direction_inverted,
                          Rz7889StopMode zero_mode,
                          Rz7889InputDuty *inputs)
{
  int32_t effective_duty;

  if ((inputs == NULL) ||
      ((zero_mode != RZ7889_STOP_COAST) &&
       (zero_mode != RZ7889_STOP_BRAKE)) ||
      (signed_duty > (int16_t)RZ7889_DUTY_MAX) ||
      (signed_duty < -(int16_t)RZ7889_DUTY_MAX))
  {
    return false;
  }

  if (signed_duty == 0)
  {
    uint16_t stop_duty = (zero_mode == RZ7889_STOP_BRAKE)
                           ? (uint16_t)RZ7889_DUTY_MAX
                           : 0U;
    inputs->fi_duty = stop_duty;
    inputs->bi_duty = stop_duty;
    return true;
  }

  effective_duty = signed_duty;
  if (direction_inverted)
  {
    effective_duty = -effective_duty;
  }

  if (effective_duty > 0)
  {
    inputs->fi_duty = (uint16_t)effective_duty;
    inputs->bi_duty = 0U;
  }
  else
  {
    inputs->fi_duty = 0U;
    inputs->bi_duty = (uint16_t)(-effective_duty);
  }

  return true;
}

bool Rz7889_Init(Rz7889 *device,
                 Rz7889WriteInputs write_inputs,
                 void *context,
                 bool direction_inverted)
{
  if ((device == NULL) || (write_inputs == NULL))
  {
    return false;
  }

  device->write_inputs = write_inputs;
  device->context = context;
  device->direction_inverted = direction_inverted;
  return Rz7889_Stop(device, RZ7889_STOP_COAST);
}

bool Rz7889_SetDuty(Rz7889 *device, int16_t signed_duty)
{
  Rz7889InputDuty inputs;

  if ((device == NULL) || (device->write_inputs == NULL) ||
      !Rz7889_ComputeInputs(signed_duty,
                            device->direction_inverted,
                            RZ7889_STOP_COAST,
                            &inputs))
  {
    return false;
  }

  return device->write_inputs(device->context,
                              inputs.fi_duty,
                              inputs.bi_duty);
}

bool Rz7889_Stop(Rz7889 *device, Rz7889StopMode mode)
{
  Rz7889InputDuty inputs;

  if ((device == NULL) || (device->write_inputs == NULL) ||
      !Rz7889_ComputeInputs(0,
                            device->direction_inverted,
                            mode,
                            &inputs))
  {
    return false;
  }

  return device->write_inputs(device->context,
                              inputs.fi_duty,
                              inputs.bi_duty);
}
