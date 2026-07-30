#include "motor_board.h"

#include <stddef.h>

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

static uint32_t MotorBoard_DutyToCompare(const MotorPwmBinding *binding,
                                         uint16_t duty)
{
  uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(binding->timer) + 1U;
  uint64_t scaled = ((uint64_t)duty * period_counts) +
                    (RZ7889_DUTY_MAX / 2U);

  return (uint32_t)(scaled / RZ7889_DUTY_MAX);
}

static bool MotorBoard_WriteInputs(void *context,
                                   uint16_t fi_duty,
                                   uint16_t bi_duty)
{
  MotorPwmBinding *binding = (MotorPwmBinding *)context;
  uint32_t fi_compare;
  uint32_t bi_compare;

  if ((binding == NULL) || (binding->timer == NULL) ||
      (fi_duty > RZ7889_DUTY_MAX) ||
      (bi_duty > RZ7889_DUTY_MAX))
  {
    return false;
  }

  fi_compare = MotorBoard_DutyToCompare(binding, fi_duty);
  bi_compare = MotorBoard_DutyToCompare(binding, bi_duty);

  /* Clear inactive inputs first so a direction reversal cannot overlap PWM. */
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

static void MotorBoard_StopPwm(void)
{
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.fi_channel, 0U);
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.bi_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.fi_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.bi_channel, 0U);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.fi_channel);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.bi_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.fi_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.bi_channel);
}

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
