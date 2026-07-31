/**
 * @file rz7889.c
 * @brief RZ7889 FI/BI 互斥方向输入抽象。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明硬件绑定、数据转换和故障边界。
 */
#include "rz7889.h"

#include <stddef.h>

/**
 * @brief 将带符号占空比转换为 FI/BI 两路互斥输入。
 *
 * 正值驱动 FI、负值驱动 BI；direction_inverted 在映射前翻转符号。零速
 * COAST 输出两路 0，BRAKE 输出两路 RZ7889_DUTY_MAX；任何正常运动状态都不会
 * 同时使能 FI 和 BI。
 */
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

/** @brief 注入硬件写回调和方向配置，并先执行 coast 停止。 */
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

/** @brief 设置带符号 PWM 占空比，范围为 -RZ7889_DUTY_MAX..+MAX。 */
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

/** @brief 以 coast 或 brake 模式生成零速度 FI/BI 停止电平。 */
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
