/**
 * @file l298n_motor_board.c
 * @brief 独立实机测试的 STM32 PWM 到 L298N IN1..IN4 绑定。
 *
 * 左轮使用 PA7/TIM3_CH2 -> IN1、PA6/TIM3_CH1 -> IN2；
 * 右轮使用 PA3/TIM2_CH4 -> IN3、PA2/TIM2_CH3 -> IN4。
 * PC0 -> ENA、PC1 -> ENB，两个使能跳帽必须拆除。本文件只由
 * JINGFANG_l298n_motor_test 链接，不会替换正式 motor_board.c。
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
  GPIO_TypeDef *enable_port;
  uint16_t enable_pin;
} L298nPwmBinding;

static L298nPwmBinding left_binding = {
  .timer = &htim3,
  .input_a_channel = TIM_CHANNEL_2,
  .input_b_channel = TIM_CHANNEL_1,
  .enable_port = MOTOR_TEST_L298N_LEFT_ENABLE_GPIO_PORT,
  .enable_pin = MOTOR_TEST_L298N_LEFT_ENABLE_GPIO_PIN
};

static L298nPwmBinding right_binding = {
  .timer = &htim2,
  .input_a_channel = TIM_CHANNEL_4,
  .input_b_channel = TIM_CHANNEL_3,
  .enable_port = MOTOR_TEST_L298N_RIGHT_ENABLE_GPIO_PORT,
  .enable_pin = MOTOR_TEST_L298N_RIGHT_ENABLE_GPIO_PIN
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
 * IN-A/IN-B 意外重叠。正常运动的互斥性由 L298n 核心保证。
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
      (binding->enable_port == NULL) ||
      (input_a_duty > L298N_DUTY_MAX) ||
      (input_b_duty > L298N_DUTY_MAX))
  {
    return false;
  }

  /* coast 先关 EN，即使 CCR 有异常残留也不再驱动桥臂。 */
  if (!enabled)
  {
    HAL_GPIO_WritePin(binding->enable_port,
                      binding->enable_pin,
                      GPIO_PIN_RESET);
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

  /* 先建立互斥输入再打开 EN，避免启动瞬间方向不确定。 */
  if (enabled)
  {
    HAL_GPIO_WritePin(binding->enable_port,
                      binding->enable_pin,
                      GPIO_PIN_SET);
  }
  return true;
}

/** @brief 将 PC0/PC1 从 ToF XSHUT 复用为 L298N 推挽使能输出。 */
static void L298nMotorBoard_InitEnablePins(void)
{
  GPIO_InitTypeDef gpio = {0};

  MOTOR_TEST_L298N_LEFT_ENABLE_GPIO_CLOCK();
  MOTOR_TEST_L298N_RIGHT_ENABLE_GPIO_CLOCK();

  HAL_GPIO_WritePin(left_binding.enable_port,
                    left_binding.enable_pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(right_binding.enable_port,
                    right_binding.enable_pin,
                    GPIO_PIN_RESET);

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Pin = left_binding.enable_pin;
  HAL_GPIO_Init(left_binding.enable_port, &gpio);
  gpio.Pin = right_binding.enable_pin;
  HAL_GPIO_Init(right_binding.enable_port, &gpio);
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
  HAL_GPIO_WritePin(left_binding.enable_port,
                    left_binding.enable_pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(right_binding.enable_port,
                    right_binding.enable_pin,
                    GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.input_a_channel, 0U);
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.input_b_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.input_a_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.input_b_channel, 0U);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.input_a_channel);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.input_b_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.input_a_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.input_b_channel);
}

/** @brief 启动四路 PWM，初始化两路 L298N 并建立 coast 初态。 */
bool MotorBoard_Init(const MotorBoardConfig *config)
{
  if ((config == NULL) || motor_board_initialized)
  {
    return false;
  }

  L298nMotorBoard_InitEnablePins();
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

/** @brief 同时更新左右 L298N 通道，任一失败立即双轮 coast。 */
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

/** @brief 将 MotorOutput 的通用停止语义映射为 L298N coast/brake。 */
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
