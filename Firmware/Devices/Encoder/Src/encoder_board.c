/**
 * @file encoder_board.c
 * @brief 两路 AB 霍尔 GPIO 采样与定时器周期边沿统计板级实现。
 *
 * 左轮使用 DRV1_A/DRV1_B，右轮使用 DRV2_A/DRV2_B；引脚绑定集中在
 * EncoderGpioBinding，解码核心不依赖具体 GPIO。TIM7 中断周期调用 ISR 采样，
 * 任务通过临界区复制一致快照；12 极对、四倍频和减速比换算在服务层配置。
 */
#include "encoder_board.h"

#include <stddef.h>

#include "main.h"
#include "quadrature_decoder.h"
#include "tim.h"

typedef struct
{
  GPIO_TypeDef *phase_a_port;
  uint16_t phase_a_pin;
  GPIO_TypeDef *phase_b_port;
  uint16_t phase_b_pin;
} EncoderGpioBinding;

typedef struct
{
  EncoderGpioBinding binding;
  QuadratureDecoder decoder;
  uint32_t edge_count;
  int8_t last_delta;
  uint32_t last_edge_time_ms;
  uint32_t last_edge_period_ms;
} EncoderChannelRuntime;

static EncoderChannelRuntime encoder_channels[ENCODER_BOARD_WHEEL_COUNT] = {
  [ENCODER_BOARD_WHEEL_LEFT] = {
    .binding = {
      .phase_a_port = DRV1_A_GPIO_Port,
      .phase_a_pin = DRV1_A_Pin,
      .phase_b_port = DRV1_B_GPIO_Port,
      .phase_b_pin = DRV1_B_Pin
    }
  },
  [ENCODER_BOARD_WHEEL_RIGHT] = {
    .binding = {
      .phase_a_port = DRV2_A_GPIO_Port,
      .phase_a_pin = DRV2_A_Pin,
      .phase_b_port = DRV2_B_GPIO_Port,
      .phase_b_pin = DRV2_B_Pin
    }
  }
};

static bool encoder_board_initialized = false;

/** @brief 直接读取 GPIO IDR 的 A/B 两位并编码为 phase_state。 */
static uint8_t EncoderBoard_ReadState(const EncoderGpioBinding *binding)
{
  uint8_t state = 0U;

  if ((binding->phase_a_port->IDR & binding->phase_a_pin) != 0U)
  {
    state |= 0x01U;
  }
  if ((binding->phase_b_port->IDR & binding->phase_b_pin) != 0U)
  {
    state |= 0x02U;
  }

  return state;
}

/** @brief 初始化一路方向解码器并用当前 GPIO 电平建立初始状态。 */
static bool EncoderBoard_InitChannel(EncoderBoardWheel wheel,
                                     bool direction_inverted)
{
  EncoderChannelRuntime *runtime = &encoder_channels[wheel];

  if (!QuadratureDecoder_Init(&runtime->decoder, direction_inverted))
  {
    return false;
  }

  runtime->edge_count = 0U;
  runtime->last_delta = 0;
  runtime->last_edge_time_ms = 0U;
  runtime->last_edge_period_ms = 0U;
  (void)QuadratureDecoder_Update(
    &runtime->decoder, EncoderBoard_ReadState(&runtime->binding));
  return true;
}

/** @brief 初始化左右解码器并启动 TIM7 周期采样中断。 */
bool EncoderBoard_Init(const EncoderBoardConfig *config)
{
  if ((config == NULL) || encoder_board_initialized)
  {
    return false;
  }

  if (!EncoderBoard_InitChannel(ENCODER_BOARD_WHEEL_LEFT,
                                config->left_direction_inverted) ||
      !EncoderBoard_InitChannel(ENCODER_BOARD_WHEEL_RIGHT,
                                config->right_direction_inverted))
  {
    return false;
  }

  __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
  if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK)
  {
    return false;
  }

  encoder_board_initialized = true;
  return true;
}

/**
 * @brief 在短临界区内复制两路计数、边沿周期和错误统计。
 * @note 不在 ISR 中调用；__DMB 保证读取到完整的 32 位字段组。
 */
bool EncoderBoard_GetSnapshot(EncoderBoardSnapshot *snapshot)
{
  uint32_t primask;

  if ((snapshot == NULL) || !encoder_board_initialized ||
      (__get_IPSR() != 0U))
  {
    return false;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  __DMB();
  for (uint32_t index = 0U;
       index < (uint32_t)ENCODER_BOARD_WHEEL_COUNT;
       ++index)
  {
    const EncoderChannelRuntime *runtime = &encoder_channels[index];

    snapshot->count[index] =
      QuadratureDecoder_GetCount(&runtime->decoder);
    snapshot->edge_count[index] = runtime->edge_count;
    snapshot->last_delta[index] = runtime->last_delta;
    snapshot->last_edge_time_ms[index] = runtime->last_edge_time_ms;
    snapshot->last_edge_period_ms[index] = runtime->last_edge_period_ms;
    snapshot->invalid_transition_count[index] =
      QuadratureDecoder_GetInvalidTransitionCount(&runtime->decoder);
    snapshot->phase_state[index] =
      QuadratureDecoder_GetState(&runtime->decoder);
  }
  __DMB();
  if (primask == 0U)
  {
    __enable_irq();
  }

  return true;
}

/**
 * @brief TIM7 ISR 采样两路 AB 电平并更新边沿时间统计。
 *
 * ISR 只访问 GPIO/解码器内存，不调用 RTOS、HAL 阻塞 API 或发布 mutex 快照；
 * 每个合法增量记录方向、累计边沿数和相邻边沿周期供低速测速。
 */
void EncoderBoard_SampleFromISR(uint32_t now_ms)
{
  if (!encoder_board_initialized)
  {
    return;
  }

  for (uint32_t index = 0U;
       index < (uint32_t)ENCODER_BOARD_WHEEL_COUNT;
       ++index)
  {
    EncoderChannelRuntime *runtime = &encoder_channels[index];
    int8_t delta = QuadratureDecoder_Update(
      &runtime->decoder, EncoderBoard_ReadState(&runtime->binding));

    if (delta != 0)
    {
      if (runtime->edge_count != 0U)
      {
        runtime->last_edge_period_ms =
          now_ms - runtime->last_edge_time_ms;
      }
      runtime->last_edge_time_ms = now_ms;
      runtime->last_delta = delta;
      runtime->edge_count++;
    }
  }
}
