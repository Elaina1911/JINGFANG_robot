/**
 * @file tb6612.c
 * @brief TB6612 方向电平和 PWM 占空比的纯 C 转换实现。
 */
#include "tb6612.h"

#include <stddef.h>

/**
 * @brief 计算一路 TB6612 的方向和 PWM 状态。
 *
 * TB6612 的推荐调速方式是把 PWM 施加在 PWMA/PWMB，AIN/BIN 只负责方向：
 * 正向为 1/0，反向为 0/1。PWM=0 时输出进入高阻滑行；PWM=1 且两路输入
 * 同为 1 时执行短刹车。正常运动绝不会让两个方向输入同时为 1。
 */
bool Tb6612_ComputeState(int16_t signed_duty,
                         bool direction_inverted,
                         Tb6612StopMode zero_mode,
                         Tb6612InputState *state)
{
  int32_t effective_duty;

  if ((state == NULL) ||
      ((zero_mode != TB6612_STOP_COAST) &&
       (zero_mode != TB6612_STOP_BRAKE)) ||
      (signed_duty > (int16_t)TB6612_DUTY_MAX) ||
      (signed_duty < -(int16_t)TB6612_DUTY_MAX))
  {
    return false;
  }

  if (signed_duty == 0)
  {
    if (zero_mode == TB6612_STOP_BRAKE)
    {
      state->pwm_duty = (uint16_t)TB6612_DUTY_MAX;
      state->input_1 = true;
      state->input_2 = true;
      state->enabled = true;
    }
    else
    {
      state->pwm_duty = 0U;
      state->input_1 = false;
      state->input_2 = false;
      state->enabled = false;
    }
    return true;
  }

  effective_duty = signed_duty;
  if (direction_inverted)
  {
    effective_duty = -effective_duty;
  }

  state->pwm_duty = (uint16_t)((effective_duty < 0)
                                 ? -effective_duty
                                 : effective_duty);
  state->input_1 = (effective_duty > 0);
  state->input_2 = (effective_duty < 0);
  state->enabled = true;
  return true;
}

/** @brief 注入硬件写回调和方向配置，初始状态强制滑行。 */
bool Tb6612_Init(Tb6612 *device,
                 Tb6612WriteInputs write_inputs,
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
  return Tb6612_Stop(device, TB6612_STOP_COAST);
}

/** @brief 将带符号占空比转换后写入 PWMA/PWMB 和方向输入。 */
bool Tb6612_SetDuty(Tb6612 *device, int16_t signed_duty)
{
  Tb6612InputState state;

  if ((device == NULL) || (device->write_inputs == NULL) ||
      !Tb6612_ComputeState(signed_duty,
                           device->direction_inverted,
                           TB6612_STOP_COAST,
                           &state))
  {
    return false;
  }

  return device->write_inputs(device->context,
                              state.pwm_duty,
                              state.input_1,
                              state.input_2,
                              state.enabled);
}

/** @brief 根据滑行/刹车语义生成零速状态并下发。 */
bool Tb6612_Stop(Tb6612 *device, Tb6612StopMode mode)
{
  Tb6612InputState state;

  if ((device == NULL) || (device->write_inputs == NULL) ||
      !Tb6612_ComputeState(0,
                           device->direction_inverted,
                           mode,
                           &state))
  {
    return false;
  }

  return device->write_inputs(device->context,
                              state.pwm_duty,
                              state.input_1,
                              state.input_2,
                              state.enabled);
}
