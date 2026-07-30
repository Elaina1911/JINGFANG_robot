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
