/**
 * @file l298n.c
 * @brief L298N 带符号 PWM 到双输入的纯 C 转换实现。
 */
#include "l298n.h"

#include <stddef.h>

/**
 * @brief 计算互斥的 IN-A/IN-B 占空比。
 *
 * 正转只对 IN-A 输出 PWM，反转只对 IN-B 输出 PWM；
 * coast 生成逻辑禁用和双输入低，brake 生成逻辑使能和双输入高。
 * 是否能物理关闭 EN 由板级适配决定；当前跳帽版不能实现真正 coast。
 * 运动状态绝不同时对两个方向输入施加 PWM。
 */
bool L298n_ComputeInputs(int16_t signed_duty,
                        bool direction_inverted,
                        L298nStopMode zero_mode,
                        L298nInputDuty *inputs)
{
  int32_t effective_duty;

  if ((inputs == NULL) ||
      ((zero_mode != L298N_STOP_COAST) &&
       (zero_mode != L298N_STOP_BRAKE)) ||
      (signed_duty > (int16_t)L298N_DUTY_MAX) ||
      (signed_duty < -(int16_t)L298N_DUTY_MAX))
  {
    return false;
  }

  if (signed_duty == 0)
  {
    bool braking = (zero_mode == L298N_STOP_BRAKE);
    uint16_t stop_duty = braking ? (uint16_t)L298N_DUTY_MAX : 0U;
    inputs->input_a_duty = stop_duty;
    inputs->input_b_duty = stop_duty;
    inputs->enabled = braking;
    return true;
  }

  effective_duty = signed_duty;
  if (direction_inverted)
  {
    effective_duty = -effective_duty;
  }

  if (effective_duty > 0)
  {
    inputs->input_a_duty = (uint16_t)effective_duty;
    inputs->input_b_duty = 0U;
  }
  else
  {
    inputs->input_a_duty = 0U;
    inputs->input_b_duty = (uint16_t)(-effective_duty);
  }
  inputs->enabled = true;
  return true;
}

/** @brief 注入 PWM 回调和方向配置，初始状态强制 coast。 */
bool L298n_Init(L298n *device,
                L298nWriteInputs write_inputs,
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
  return L298n_Stop(device, L298N_STOP_COAST);
}

/** @brief 将带符号占空比计算后写入底层双输入。 */
bool L298n_SetDuty(L298n *device, int16_t signed_duty)
{
  L298nInputDuty inputs;

  if ((device == NULL) || (device->write_inputs == NULL) ||
      !L298n_ComputeInputs(signed_duty,
                          device->direction_inverted,
                          L298N_STOP_COAST,
                          &inputs))
  {
    return false;
  }

  return device->write_inputs(device->context,
                              inputs.input_a_duty,
                              inputs.input_b_duty,
                              inputs.enabled);
}

/** @brief 根据 coast/brake 生成零速输入并下发。 */
bool L298n_Stop(L298n *device, L298nStopMode mode)
{
  L298nInputDuty inputs;

  if ((device == NULL) || (device->write_inputs == NULL) ||
      !L298n_ComputeInputs(0,
                          device->direction_inverted,
                          mode,
                          &inputs))
  {
    return false;
  }

  return device->write_inputs(device->context,
                              inputs.input_a_duty,
                              inputs.input_b_duty,
                              inputs.enabled);
}
