/**
 * @file motor_board.c
 * @brief 两路定时器 PWM 到 RZ7889 FI/BI 输入的板级绑定。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明硬件绑定、数据转换和故障边界。
 */
#include "motor_board.h"

#include "lift_board.h"

#include <stddef.h>

#include "platform.h"
#include "tim.h"

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint32_t fi_channel;
  uint32_t bi_channel;
} MotorPwmBinding;

static MotorPwmBinding left_binding = {
  .timer = &htim3,
  .fi_channel = TIM_CHANNEL_2,
  .bi_channel = TIM_CHANNEL_1
};

static MotorPwmBinding right_binding = {
  .timer = &htim2,
  .fi_channel = TIM_CHANNEL_4,
  .bi_channel = TIM_CHANNEL_3
};

static Rz7889 left_motor;
static Rz7889 right_motor;
static bool motor_board_initialized = false;

/** @brief 将 0..RZ7889_DUTY_MAX 线性映射为对应 TIM ARR 比较值。 */
static uint32_t MotorBoard_DutyToCompare(const MotorPwmBinding *binding,
                                         uint16_t duty)
{
  uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(binding->timer) + 1U;
  uint64_t scaled = ((uint64_t)duty * period_counts) +
                    (RZ7889_DUTY_MAX / 2U);

  return (uint32_t)(scaled / RZ7889_DUTY_MAX);
}

/**
 * @brief 写入一路 FI/BI PWM，并先清除待关闭方向，避免换向重叠导通。
 * @pre FI/BI 占空比必须已经由 Rz7889_ComputeInputs 校验并保证互斥。
 * @note 保留绑定/定时器生命周期检查，但不重复验证设备层已建立的占空比不变量。
 */
static bool MotorBoard_WriteInputs(void *context,
                                   uint16_t fi_duty,
                                   uint16_t bi_duty)
{
  MotorPwmBinding *binding = (MotorPwmBinding *)context;
  uint32_t fi_compare;
  uint32_t bi_compare;

  if ((binding == NULL) || (binding->timer == NULL))
  {
    return false;
  }

  fi_compare = MotorBoard_DutyToCompare(binding, fi_duty);
  bi_compare = MotorBoard_DutyToCompare(binding, bi_duty);

  /* 先清除即将关闭的方向，换向时绝不让 FI/BI 重叠导通。 */
  if (fi_compare == 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer, binding->fi_channel, 0U);
  }
  if (bi_compare == 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer, binding->bi_channel, 0U);
  }
  if (fi_compare != 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer, binding->fi_channel, fi_compare);
  }
  if (bi_compare != 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer, binding->bi_channel, bi_compare);
  }

  return true;
}

/** @brief 将一路定时器的 FI/BI 通道置零并启动；任一通道失败则回滚。 */
static bool MotorBoard_StartBinding(const MotorPwmBinding *binding)
{
  __HAL_TIM_SET_COMPARE(binding->timer, binding->fi_channel, 0U);
  __HAL_TIM_SET_COMPARE(binding->timer, binding->bi_channel, 0U);

  if (HAL_TIM_PWM_Start(binding->timer, binding->fi_channel) != HAL_OK)
  {
    return false;
  }
  if (HAL_TIM_PWM_Start(binding->timer, binding->bi_channel) != HAL_OK)
  {
    (void)HAL_TIM_PWM_Stop(binding->timer, binding->fi_channel);
    return false;
  }

  return true;
}

/** @brief 关闭两路四个 PWM 通道并清零比较寄存器。 */
static void MotorBoard_StopPwm(void)
{
  if ((left_binding.timer != NULL) && (left_binding.timer->Instance != NULL))
  {
    __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.fi_channel, 0U);
    __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.bi_channel, 0U);
    (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.fi_channel);
    (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.bi_channel);
  }
  if ((right_binding.timer != NULL) && (right_binding.timer->Instance != NULL))
  {
    __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.fi_channel, 0U);
    __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.bi_channel, 0U);
    (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.fi_channel);
    (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.bi_channel);
  }
}

/** @brief 为 Platform_Panic 提供不依赖初始化状态的最终 PWM 停机路径。 */
void Platform_PanicStopOutputs(void)
{
  MotorBoard_StopPwm();
  LiftBoard_EmergencyStop();
}

/** @brief 启动左右 PWM、注入 RZ7889 回调并确保初始为 coast。 */
bool MotorBoard_Init(const MotorBoardConfig *config)
{
  if ((config == NULL) || motor_board_initialized)
  {
    return false;
  }

  if (!MotorBoard_StartBinding(&left_binding) ||
      !MotorBoard_StartBinding(&right_binding))
  {
    MotorBoard_StopPwm();
    return false;
  }

  if (!Rz7889_Init(&left_motor,
                   MotorBoard_WriteInputs,
                   &left_binding,
                   config->left_direction_inverted) ||
      !Rz7889_Init(&right_motor,
                   MotorBoard_WriteInputs,
                   &right_binding,
                   config->right_direction_inverted))
  {
    MotorBoard_StopPwm();
    return false;
  }

  motor_board_initialized = true;
  return true;
}

/** @brief 同时更新左右轮占空比；任一路写失败则双轮 coast。 */
bool MotorBoard_SetDuty(int16_t left_duty, int16_t right_duty)
{
  if (!motor_board_initialized)
  {
    return false;
  }

  if (!Rz7889_SetDuty(&left_motor, left_duty) ||
      !Rz7889_SetDuty(&right_motor, right_duty))
  {
    (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
    return false;
  }

  return true;
}

/** @brief 以指定模式停止两轮，并返回两路硬件写入是否都成功。 */
bool MotorBoard_StopAll(Rz7889StopMode mode)
{
  bool left_stopped;
  bool right_stopped;

  if (!motor_board_initialized)
  {
    return false;
  }

  left_stopped = Rz7889_Stop(&left_motor, mode);
  right_stopped = Rz7889_Stop(&right_motor, mode);
  return left_stopped && right_stopped;
}
