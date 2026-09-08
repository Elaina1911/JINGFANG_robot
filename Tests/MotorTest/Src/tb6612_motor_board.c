/**
 * @file tb6612_motor_board.c
 * @brief 独立实机测试的 STM32 PWM/GPIO 到 TB6612 绑定。
 *
 * 当前测试使用两路 PWM 和四路 GPIO：
 *
 * - 左轮：PWMA=PA7/TIM3_CH2，AIN1=PA6，AIN2=PA0；
 * - 右轮：PWMB=PA3/TIM2_CH4，BIN1=PA2，BIN2=PA1；
 * - STBY：外部固定接 5 V，不占用 MCU 引脚。
 *
 * PA6/PA2 原本是 CubeMX 的 PWM 复用脚，测试初始化时会重新配置为推挽
 * GPIO；PA0/PA1 在新板正式固件属于 DRV3，因此 TB6612 目标只能作为独立
 * 旧板测试烧录，不能与升降杆测试同时运行。PD12/PD13 保留给左轮 AB 编码器。
 */
#include "motor_board.h"

#include <stddef.h>

#include "main.h"
#include "tb6612.h"
#include "tim.h"

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint32_t pwm_channel;
  GPIO_TypeDef *input_1_port;
  uint16_t input_1_pin;
  GPIO_TypeDef *input_2_port;
  uint16_t input_2_pin;
} Tb6612PwmBinding;

static Tb6612PwmBinding left_binding = {
  .timer = &htim3,
  .pwm_channel = TIM_CHANNEL_2,
  .input_1_port = GPIOA,
  .input_1_pin = GPIO_PIN_6,
  .input_2_port = GPIOA,
  .input_2_pin = GPIO_PIN_0
};

static Tb6612PwmBinding right_binding = {
  .timer = &htim2,
  .pwm_channel = TIM_CHANNEL_4,
  .input_1_port = GPIOA,
  .input_1_pin = GPIO_PIN_2,
  .input_2_port = GPIOA,
  .input_2_pin = GPIO_PIN_1
};

static Tb6612 left_motor;
static Tb6612 right_motor;
static bool motor_board_initialized = false;

/** @brief 将方向 GPIO 重新配置为推挽输出，并先写入全低安全状态。 */
static void Tb6612MotorBoard_InitDirectionGpio(void)
{
  GPIO_InitTypeDef gpio = {0};

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;

  gpio.Pin = left_binding.input_1_pin;
  HAL_GPIO_Init(left_binding.input_1_port, &gpio);
  gpio.Pin = right_binding.input_1_pin;
  HAL_GPIO_Init(right_binding.input_1_port, &gpio);
  gpio.Pin = left_binding.input_2_pin;
  HAL_GPIO_Init(left_binding.input_2_port, &gpio);
  gpio.Pin = right_binding.input_2_pin;
  HAL_GPIO_Init(right_binding.input_2_port, &gpio);

  HAL_GPIO_WritePin(left_binding.input_1_port,
                    left_binding.input_1_pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(left_binding.input_2_port,
                    left_binding.input_2_pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(right_binding.input_1_port,
                    right_binding.input_1_pin,
                    GPIO_PIN_RESET);
  HAL_GPIO_WritePin(right_binding.input_2_port,
                    right_binding.input_2_pin,
                    GPIO_PIN_RESET);
}

/** @brief 将 0..10000 的逻辑占空比线性映射为定时器 CCR。 */
static uint32_t Tb6612MotorBoard_DutyToCompare(const Tb6612PwmBinding *binding,
                                                uint16_t duty)
{
  uint32_t period_counts = __HAL_TIM_GET_AUTORELOAD(binding->timer) + 1U;
  uint64_t scaled = ((uint64_t)duty * period_counts) +
                    (TB6612_DUTY_MAX / 2U);

  return (uint32_t)(scaled / TB6612_DUTY_MAX);
}

/**
 * @brief 以“先关 PWM、再换向、最后恢复 PWM”的顺序更新一路 TB6612。
 *
 * 这样可避免方向 GPIO 改变瞬间仍有 PWM 脉冲，缩小换向时的直通风险。TB6612
 * 的滑行由 PWMA/PWMB=0 实现，刹车由 PWM=100% 且两个方向输入同时为高实现。
 */
static bool Tb6612MotorBoard_WriteInputs(void *context,
                                         uint16_t pwm_duty,
                                         bool input_1,
                                         bool input_2,
                                         bool enabled)
{
  Tb6612PwmBinding *binding = (Tb6612PwmBinding *)context;
  uint32_t compare;

  if ((binding == NULL) || (binding->timer == NULL) ||
      (pwm_duty > TB6612_DUTY_MAX))
  {
    return false;
  }

  /* 先撤掉 PWM，确保改变 AIN/BIN 时电机桥不再施加有效驱动。 */
  __HAL_TIM_SET_COMPARE(binding->timer, binding->pwm_channel, 0U);

  HAL_GPIO_WritePin(binding->input_1_port,
                    binding->input_1_pin,
                    input_1 ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(binding->input_2_port,
                    binding->input_2_pin,
                    input_2 ? GPIO_PIN_SET : GPIO_PIN_RESET);

  if (!enabled)
  {
    return true;
  }

  compare = Tb6612MotorBoard_DutyToCompare(binding, pwm_duty);
  __HAL_TIM_SET_COMPARE(binding->timer, binding->pwm_channel, compare);
  return true;
}

/** @brief 将一路 TB6612 的 PWMA/PWMB 通道置零并启动 PWM 输出。 */
static bool Tb6612MotorBoard_StartBinding(const Tb6612PwmBinding *binding)
{
  __HAL_TIM_SET_COMPARE(binding->timer, binding->pwm_channel, 0U);
  return HAL_TIM_PWM_Start(binding->timer, binding->pwm_channel) == HAL_OK;
}

/** @brief 回滚初始化失败时已启动的 PWM 通道。 */
static void Tb6612MotorBoard_StopPwm(void)
{
  __HAL_TIM_SET_COMPARE(left_binding.timer, left_binding.pwm_channel, 0U);
  __HAL_TIM_SET_COMPARE(right_binding.timer, right_binding.pwm_channel, 0U);
  (void)HAL_TIM_PWM_Stop(left_binding.timer, left_binding.pwm_channel);
  (void)HAL_TIM_PWM_Stop(right_binding.timer, right_binding.pwm_channel);
  Tb6612MotorBoard_InitDirectionGpio();
}

/** @brief 启动两路 PWMA/PWMB，初始化方向 GPIO 和 TB6612 核心。 */
bool MotorBoard_Init(const MotorBoardConfig *config)
{
  if ((config == NULL) || motor_board_initialized)
  {
    return false;
  }

  Tb6612MotorBoard_InitDirectionGpio();

  if (!Tb6612MotorBoard_StartBinding(&left_binding) ||
      !Tb6612MotorBoard_StartBinding(&right_binding))
  {
    Tb6612MotorBoard_StopPwm();
    return false;
  }

  if (!Tb6612_Init(&left_motor,
                   Tb6612MotorBoard_WriteInputs,
                   &left_binding,
                   config->left_direction_inverted) ||
      !Tb6612_Init(&right_motor,
                   Tb6612MotorBoard_WriteInputs,
                   &right_binding,
                   config->right_direction_inverted))
  {
    Tb6612MotorBoard_StopPwm();
    return false;
  }

  motor_board_initialized = true;
  return true;
}

/** @brief 同时更新左右 TB6612 通道；任一路失败则双轮滑行停止。 */
bool MotorBoard_SetDuty(int16_t left_duty, int16_t right_duty)
{
  if (!motor_board_initialized)
  {
    return false;
  }

  if (!Tb6612_SetDuty(&left_motor, left_duty) ||
      !Tb6612_SetDuty(&right_motor, right_duty))
  {
    (void)MotorBoard_StopAll(RZ7889_STOP_COAST);
    return false;
  }
  return true;
}

/**
 * @brief 将 MotorOutput 的停止语义映射为 TB6612 状态。
 * @note RZ7889_STOP_* 名称来自正式 MotorBoard 公共接口，测试板级实现只在此处转换。
 */
bool MotorBoard_StopAll(Rz7889StopMode mode)
{
  Tb6612StopMode tb6612_mode;
  bool left_stopped;
  bool right_stopped;

  if (!motor_board_initialized)
  {
    return false;
  }

  if (mode == RZ7889_STOP_COAST)
  {
    tb6612_mode = TB6612_STOP_COAST;
  }
  else if (mode == RZ7889_STOP_BRAKE)
  {
    tb6612_mode = TB6612_STOP_BRAKE;
  }
  else
  {
    return false;
  }

  left_stopped = Tb6612_Stop(&left_motor, tb6612_mode);
  right_stopped = Tb6612_Stop(&right_motor, tb6612_mode);
  return left_stopped && right_stopped;
}
