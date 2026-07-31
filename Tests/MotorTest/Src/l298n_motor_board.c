/**
 * @file l298n_motor_board.c
 * @brief 独立实机测试的 STM32 PWM 到 L298N IN1..IN4 绑定。
 *
 * 左轮使用 PA7/TIM3_CH2 -> IN1、PA6/TIM3_CH1 -> IN2；
 * 右轮使用 PA3/TIM2_CH4 -> IN3、PA2/TIM2_CH3 -> IN4。
 * ENA/ENB 保留模块跳帽并固定为高，不再占用额外 MCU 引脚。本文件只由
 * JINGFANG_l298n_motor_test 链接，不会替换正式 motor_board.c。
 *
 * @warning EN 固定为高后，IN-A=IN-B=0 是电气制动而不是真正的 coast。
 *          该限制只用于临时实机点动测试，正式产品仍使用原理图 RZ7889。
 */
#include "motor_board.h"

#include <stddef.h>

#include "l298n.h"
#include "motor_test_config.h"
#include "tim.h"

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint32_t input_a_channel;
  uint32_t input_b_channel;
} L298nPwmBinding;

static L298nPwmBinding left_binding = {
  .timer = &htim3,
  .input_a_channel = TIM_CHANNEL_2,
  .input_b_channel = TIM_CHANNEL_1
};

static L298nPwmBinding right_binding = {
  .timer = &htim2,
  .input_a_channel = TIM_CHANNEL_4,
  .input_b_channel = TIM_CHANNEL_3
};

static L298n left_motor;
static L298n right_motor;
static bool motor_board_initialized = false;

/** @brief 将 0..10000 的逻辑占空比线性映射为定时器 CCR。 */
static uint32_t L298nMotorBoard_DutyToCompare(const L298nPwmBinding *binding,
                                              uint16_t duty)
{
  uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(binding->timer) + 1U;
  uint64_t scaled = ((uint64_t)duty * period_counts) +
                    (L298N_DUTY_MAX / 2U);

  return (uint32_t)(scaled / L298N_DUTY_MAX);
}

/**
 * @brief 先清除应关断方向，再写入应导通方向的 CCR。
 *
 * 换向时先将旧输入清零，避免因寄存器写入顺序出现
 * IN-A/IN-B 意外重叠。ENA/ENB 由模块跳帽固定为高，因此
 * enabled=false 只能强制两路输入为零，不能断开桥臂实现 coast。
 * 正常运动的互斥性由 L298n 核心保证。
 */
static bool L298nMotorBoard_WriteInputs(void *context,
                                        uint16_t input_a_duty,
                                        uint16_t input_b_duty,
                                        bool enabled)
{
  L298nPwmBinding *binding = (L298nPwmBinding *)context;
  uint32_t input_a_compare;
  uint32_t input_b_compare;

  if ((binding == NULL) || (binding->timer == NULL) ||
      (input_a_duty > L298N_DUTY_MAX) ||
      (input_b_duty > L298N_DUTY_MAX))
  {
    return false;
  }

  /* 跳帽使 EN 常高；逻辑禁用只能退化为 IN-A=IN-B=0 的安全停止。 */
  if (!enabled)
  {
    input_a_duty = 0U;
    input_b_duty = 0U;
  }

  input_a_compare = L298nMotorBoard_DutyToCompare(binding, input_a_duty);
  input_b_compare = L298nMotorBoard_DutyToCompare(binding, input_b_duty);

  if (input_a_compare == 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer,
                          binding->input_a_channel,
                          0U);
  }
  if (input_b_compare == 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer,
                          binding->input_b_channel,
                          0U);
  }
  if (input_a_compare != 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer,
                          binding->input_a_channel,
                          input_a_compare);
  }
  if (input_b_compare != 0U)
  {
    __HAL_TIM_SET_COMPARE(binding->timer,
                          binding->input_b_channel,
                          input_b_compare);
  }

  return true;
}

/** @brief 将一路 L298N 的两个 PWM 通道以零占空比启动。 */
static bool L298nMotorBoard_StartBinding(const L298nPwmBinding *binding)
{
  __HAL_TIM_SET_COMPARE(binding->timer, binding->input_a_channel, 0U);
  __HAL_TIM_SET_COMPARE(binding->timer, binding->input_b_channel, 0U);

  if (HAL_TIM_PWM_Start(binding->timer,
                        binding->input_a_channel) != HAL_OK)
  {
    return false;
  }
  if (HAL_TIM_PWM_Start(binding->timer,
                        binding->input_b_channel) != HAL_OK)
  {
    (void)HAL_TIM_PWM_Stop(binding->timer, binding->input_a_channel);
    return false;
  }
  return true;
}

/** @brief 回滚初始化失败时启动的全部 PWM 通道。 */
static void L298nMotorBoard_StopPwm(void)
{
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.input_a_channel, 0U);
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.input_b_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.input_a_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.input_b_channel, 0U);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.input_a_channel);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.input_b_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.input_a_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.input_b_channel);
}

/** @brief 启动四路 PWM，初始化两路 L298N 并建立全低安全初态。 */
bool MotorBoard_Init(const MotorBoardConfig *config)
{
  if ((config == NULL) || motor_board_initialized)
  {
    return false;
  }

  if (!L298nMotorBoard_StartBinding(&left_binding) ||
      !L298nMotorBoard_StartBinding(&right_binding))
  {
    L298nMotorBoard_StopPwm();
    return false;
  }

  if (!L298n_Init(&left_motor,
                  L298nMotorBoard_WriteInputs,
                  &left_binding,
                  config->left_direction_inverted) ||
      !L298n_Init(&right_motor,
                  L298nMotorBoard_WriteInputs,
                  &right_binding,
                  config->right_direction_inverted))
  {
    L298nMotorBoard_StopPwm();
    return false;
  }

  motor_board_initialized = true;
  return true;
}

/** @brief 同时更新左右 L298N 通道，任一失败立即将四个输入清零。 */
bool MotorBoard_SetDuty(int16_t left_duty, int16_t right_duty)
{
  if (!motor_board_initialized)
  {
    return false;
  }

  if (!L298n_SetDuty(&left_motor, left_duty) ||
      !L298n_SetDuty(&right_motor, right_duty))
  {
    (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
    return false;
  }
  return true;
}

/**
 * @brief 将 MotorOutput 的停止语义映射为 L298N 双输入状态。
 *
 * EN 跳帽固定为高，所以 RZ7889_STOP_COAST 只能映射为两输入低，
 * 实际表现为 L298N 快速停止；RZ7889_STOP_BRAKE 映射为两输入高。
 */
bool MotorBoard_StopAll(Rz7889StopMode mode)
{
  L298nStopMode l298n_mode;
  bool left_stopped;
  bool right_stopped;

  if (!motor_board_initialized)
  {
    return false;
  }

  if (mode == RZ7889_STOP_COAST)
  {
    l298n_mode = L298N_STOP_COAST;
  }
  else if (mode == RZ7889_STOP_BRAKE)
  {
    l298n_mode = L298N_STOP_BRAKE;
  }
  else
  {
    return false;
  }

  left_stopped = L298n_Stop(&left_motor, l298n_mode);
  right_stopped = L298n_Stop(&right_motor, l298n_mode);
  return left_stopped && right_stopped;
}
