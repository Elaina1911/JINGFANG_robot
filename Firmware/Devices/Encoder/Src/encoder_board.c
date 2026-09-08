/**
 * @file encoder_board.c
 * @brief 两路 AB 霍尔硬件正交编码器板级实现。
 *
 * 左轮使用 TIM4_CH1/CH2（PD12/PD13），右轮使用 TIM8_CH1/CH2
 *（PC6/PC7）。定时器硬件持续完成 AB 相判向和四倍频计数，任务周期读取 CNT
 * 并扩展成 32 位累计位置；不再使用 TIM7 高频中断轮询 GPIO。
 */
#include "encoder_board.h"

#include <stddef.h>

#include "main.h"
#include "tim.h"

/** @brief 单轮硬件计数器及软件扩展状态。 */
typedef struct
{
  TIM_HandleTypeDef *timer;
  GPIO_TypeDef *phase_a_port;
  uint16_t phase_a_pin;
  GPIO_TypeDef *phase_b_port;
  uint16_t phase_b_pin;
  bool direction_inverted;
  uint16_t previous_counter;
  int32_t total_count;
  uint32_t edge_count;
  int8_t last_delta;
  uint32_t last_edge_time_ms;
  uint32_t last_edge_period_ms;
} EncoderChannelRuntime;

static EncoderChannelRuntime encoder_channels[ENCODER_BOARD_WHEEL_COUNT] = {
  [ENCODER_BOARD_WHEEL_LEFT] = {
    .timer = &htim4,
    .phase_a_port = DRV1_A_GPIO_Port,
    .phase_a_pin = DRV1_A_Pin,
    .phase_b_port = DRV1_B_GPIO_Port,
    .phase_b_pin = DRV1_B_Pin
  },
  [ENCODER_BOARD_WHEEL_RIGHT] = {
    .timer = &htim8,
    .phase_a_port = DRV2_A_GPIO_Port,
    .phase_a_pin = DRV2_A_Pin,
    .phase_b_port = DRV2_B_GPIO_Port,
    .phase_b_pin = DRV2_B_Pin
  }
};

static bool encoder_board_initialized;

/** @brief 读取仍可通过 GPIO IDR 观察的当前 AB 两位电平。 */
static uint8_t EncoderBoard_ReadPhaseState(const EncoderChannelRuntime *runtime)
{
  uint8_t state = 0U;

  if ((runtime->phase_a_port->IDR & runtime->phase_a_pin) != 0U)
  {
    state |= 0x01U;
  }
  if ((runtime->phase_b_port->IDR & runtime->phase_b_pin) != 0U)
  {
    state |= 0x02U;
  }
  return state;
}

/** @brief 初始化并同时启动两路定时器编码器接口。 */
bool EncoderBoard_Init(const EncoderBoardConfig *config)
{
  if ((config == NULL) || encoder_board_initialized)
  {
    return false;
  }

  encoder_channels[ENCODER_BOARD_WHEEL_LEFT].direction_inverted =
    config->left_direction_inverted;
  encoder_channels[ENCODER_BOARD_WHEEL_RIGHT].direction_inverted =
    config->right_direction_inverted;

  __HAL_TIM_SET_COUNTER(&htim4, 0U);
  __HAL_TIM_SET_COUNTER(&htim8, 0U);
  if (HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK)
  {
    return false;
  }
  if (HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL) != HAL_OK)
  {
    (void)HAL_TIM_Encoder_Stop(&htim4, TIM_CHANNEL_ALL);
    return false;
  }

  for (uint32_t index = 0U;
       index < (uint32_t)ENCODER_BOARD_WHEEL_COUNT;
       ++index)
  {
    EncoderChannelRuntime *runtime = &encoder_channels[index];
    runtime->previous_counter =
      (uint16_t)__HAL_TIM_GET_COUNTER(runtime->timer);
    runtime->total_count = 0;
    runtime->edge_count = 0U;
    runtime->last_delta = 0;
    runtime->last_edge_time_ms = 0U;
    runtime->last_edge_period_ms = 0U;
  }

  encoder_board_initialized = true;
  return true;
}

/**
 * @brief 读取两路硬件 CNT，以 16 位模运算扩展累计位置并生成测速快照。
 *
 * 10 ms 服务周期内不可能跨越半个 16 位计数范围，因此将无符号计数差转换为
 * int16_t 可同时正确处理正转、反转和 0/65535 回绕。
 */
bool EncoderBoard_GetSnapshot(EncoderBoardSnapshot *snapshot, uint32_t now_ms)
{
  if ((snapshot == NULL) || !encoder_board_initialized ||
      (__get_IPSR() != 0U))
  {
    return false;
  }

  for (uint32_t index = 0U;
       index < (uint32_t)ENCODER_BOARD_WHEEL_COUNT;
       ++index)
  {
    EncoderChannelRuntime *runtime = &encoder_channels[index];
    const uint16_t counter =
      (uint16_t)__HAL_TIM_GET_COUNTER(runtime->timer);
    int32_t delta = (int32_t)(int16_t)(counter - runtime->previous_counter);

    runtime->previous_counter = counter;
    if (runtime->direction_inverted)
    {
      delta = -delta;
    }

    runtime->total_count += delta;
    if (delta != 0)
    {
      const uint32_t magnitude = (uint32_t)((delta < 0) ? -delta : delta);
      runtime->edge_count += magnitude;
      if (runtime->last_edge_time_ms != 0U)
      {
        runtime->last_edge_period_ms = now_ms - runtime->last_edge_time_ms;
      }
      runtime->last_edge_time_ms = now_ms;
      runtime->last_delta = (delta > 0) ? 1 : -1;
    }

    snapshot->count[index] = runtime->total_count;
    snapshot->edge_count[index] = runtime->edge_count;
    snapshot->last_delta[index] = runtime->last_delta;
    snapshot->last_edge_time_ms[index] = runtime->last_edge_time_ms;
    snapshot->last_edge_period_ms[index] = runtime->last_edge_period_ms;
    snapshot->invalid_transition_count[index] = 0U;
    snapshot->phase_state[index] = EncoderBoard_ReadPhaseState(runtime);
  }

  return true;
}
