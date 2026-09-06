/**
 * @file dock_ir.c
 * @brief PF6/PF7/PF8 三路 38 kHz 解调红外接收和 NEC 帧解析。
 */
#include "dock_ir.h"

#include <stddef.h>
#include <string.h>

#include "main.h"

#define DOCK_IR_GPIO_PORT GPIOF
#define DOCK_IR_LEFT_PIN GPIO_PIN_6
#define DOCK_IR_CENTER_PIN GPIO_PIN_7
#define DOCK_IR_RIGHT_PIN GPIO_PIN_8
#define DOCK_IR_ALL_PINS \
  (DOCK_IR_LEFT_PIN | DOCK_IR_CENTER_PIN | DOCK_IR_RIGHT_PIN)

#define DOCK_IR_NEC_LEADER_LOW_MIN_US 8000U
#define DOCK_IR_NEC_LEADER_LOW_MAX_US 10000U
#define DOCK_IR_NEC_LEADER_HIGH_MIN_US 3500U
#define DOCK_IR_NEC_LEADER_HIGH_MAX_US 5500U
#define DOCK_IR_NEC_REPEAT_HIGH_MIN_US 1800U
#define DOCK_IR_NEC_REPEAT_HIGH_MAX_US 2800U
#define DOCK_IR_NEC_BIT_LOW_MIN_US 350U
#define DOCK_IR_NEC_BIT_LOW_MAX_US 800U
#define DOCK_IR_NEC_ZERO_HIGH_MIN_US 300U
#define DOCK_IR_NEC_ZERO_HIGH_MAX_US 900U
#define DOCK_IR_NEC_ONE_HIGH_MIN_US 1200U
#define DOCK_IR_NEC_ONE_HIGH_MAX_US 2200U
#define DOCK_IR_NEC_BIT_COUNT 32U

typedef enum
{
  DOCK_IR_DECODE_WAIT_LEADER_LOW = 0,
  DOCK_IR_DECODE_WAIT_LEADER_HIGH,
  DOCK_IR_DECODE_WAIT_REPEAT_LOW,
  DOCK_IR_DECODE_WAIT_BIT_LOW,
  DOCK_IR_DECODE_WAIT_BIT_HIGH
} DockIrDecodeState;

typedef struct
{
  DockIrDecodeState decode_state;
  uint32_t edge_count;
  uint32_t valid_frame_count;
  uint32_t repeat_frame_count;
  uint32_t decode_error_count;
  uint32_t last_low_us;
  uint32_t last_high_us;
  uint32_t last_frame_ms;
  uint32_t raw_code;
  uint32_t working_code;
  uint32_t last_edge_cycles;
  uint8_t bit_index;
  uint8_t address;
  uint8_t command;
  bool frame_valid;
  bool last_edge_valid;
  bool last_level_low;
} DockIrChannelState;

static DockIrChannelState dock_ir_channels[DOCK_IR_SENSOR_COUNT];
static uint32_t dock_ir_cycles_per_us;
static volatile uint32_t dock_ir_sequence;
static volatile bool dock_ir_started;

static bool DockIr_DurationInRange(uint32_t duration_us,
                                   uint32_t minimum_us,
                                   uint32_t maximum_us)
{
  return (duration_us >= minimum_us) && (duration_us <= maximum_us);
}

static void DockIr_ResetDecoder(DockIrChannelState *channel)
{
  channel->decode_state = DOCK_IR_DECODE_WAIT_LEADER_LOW;
  channel->working_code = 0U;
  channel->bit_index = 0U;
}

static void DockIr_RecordDecodeError(DockIrChannelState *channel)
{
  channel->decode_error_count++;
  DockIr_ResetDecoder(channel);
}

static void DockIr_PublishNecFrame(DockIrChannelState *channel,
                                   uint32_t now_ms)
{
  uint8_t address = (uint8_t)(channel->working_code & UINT32_C(0xFF));
  uint8_t address_inverse =
      (uint8_t)((channel->working_code >> 8U) & UINT32_C(0xFF));
  uint8_t command =
      (uint8_t)((channel->working_code >> 16U) & UINT32_C(0xFF));
  uint8_t command_inverse =
      (uint8_t)((channel->working_code >> 24U) & UINT32_C(0xFF));

  if ((((uint8_t)(address ^ address_inverse)) != UINT8_C(0xFF)) ||
      (((uint8_t)(command ^ command_inverse)) != UINT8_C(0xFF)))
  {
    DockIr_RecordDecodeError(channel);
    return;
  }

  channel->raw_code = channel->working_code;
  channel->address = address;
  channel->command = command;
  channel->last_frame_ms = now_ms;
  channel->frame_valid = true;
  channel->valid_frame_count++;
  DockIr_ResetDecoder(channel);
}

static void DockIr_PublishRepeat(DockIrChannelState *channel,
                                 uint32_t now_ms)
{
  if (channel->frame_valid)
  {
    channel->last_frame_ms = now_ms;
    channel->repeat_frame_count++;
  }
  DockIr_ResetDecoder(channel);
}

static void DockIr_ProcessDuration(DockIrChannelState *channel,
                                   bool previous_level_low,
                                   uint32_t duration_us,
                                   uint32_t now_ms)
{
  if (previous_level_low)
  {
    channel->last_low_us = duration_us;
  }
  else
  {
    channel->last_high_us = duration_us;
  }

  /* 任意阶段重新看到 9 ms leader low 都直接重同步到新帧。 */
  if (previous_level_low &&
      DockIr_DurationInRange(duration_us,
                             DOCK_IR_NEC_LEADER_LOW_MIN_US,
                             DOCK_IR_NEC_LEADER_LOW_MAX_US))
  {
    channel->decode_state = DOCK_IR_DECODE_WAIT_LEADER_HIGH;
    channel->working_code = 0U;
    channel->bit_index = 0U;
    return;
  }

  switch (channel->decode_state)
  {
    case DOCK_IR_DECODE_WAIT_LEADER_LOW:
      /* 空闲时的普通高/低脉冲不记错误，只等待下一次合法 leader。 */
      break;

    case DOCK_IR_DECODE_WAIT_LEADER_HIGH:
      if (previous_level_low)
      {
        DockIr_RecordDecodeError(channel);
      }
      else if (DockIr_DurationInRange(duration_us,
                                      DOCK_IR_NEC_LEADER_HIGH_MIN_US,
                                      DOCK_IR_NEC_LEADER_HIGH_MAX_US))
      {
        channel->decode_state = DOCK_IR_DECODE_WAIT_BIT_LOW;
      }
      else if (DockIr_DurationInRange(duration_us,
                                      DOCK_IR_NEC_REPEAT_HIGH_MIN_US,
                                      DOCK_IR_NEC_REPEAT_HIGH_MAX_US))
      {
        channel->decode_state = DOCK_IR_DECODE_WAIT_REPEAT_LOW;
      }
      else
      {
        DockIr_RecordDecodeError(channel);
      }
      break;

    case DOCK_IR_DECODE_WAIT_REPEAT_LOW:
      if (previous_level_low &&
          DockIr_DurationInRange(duration_us,
                                 DOCK_IR_NEC_BIT_LOW_MIN_US,
                                 DOCK_IR_NEC_BIT_LOW_MAX_US))
      {
        DockIr_PublishRepeat(channel, now_ms);
      }
      else
      {
        DockIr_RecordDecodeError(channel);
      }
      break;

    case DOCK_IR_DECODE_WAIT_BIT_LOW:
      if (previous_level_low &&
          DockIr_DurationInRange(duration_us,
                                 DOCK_IR_NEC_BIT_LOW_MIN_US,
                                 DOCK_IR_NEC_BIT_LOW_MAX_US))
      {
        channel->decode_state = DOCK_IR_DECODE_WAIT_BIT_HIGH;
      }
      else
      {
        DockIr_RecordDecodeError(channel);
      }
      break;

    case DOCK_IR_DECODE_WAIT_BIT_HIGH:
      if (previous_level_low)
      {
        DockIr_RecordDecodeError(channel);
        break;
      }

      if (DockIr_DurationInRange(duration_us,
                                 DOCK_IR_NEC_ZERO_HIGH_MIN_US,
                                 DOCK_IR_NEC_ZERO_HIGH_MAX_US))
      {
        /* bit 0 保持对应位为 0。 */
      }
      else if (DockIr_DurationInRange(duration_us,
                                      DOCK_IR_NEC_ONE_HIGH_MIN_US,
                                      DOCK_IR_NEC_ONE_HIGH_MAX_US))
      {
        channel->working_code |= UINT32_C(1) << channel->bit_index;
      }
      else
      {
        DockIr_RecordDecodeError(channel);
        break;
      }

      channel->bit_index++;
      if (channel->bit_index >= DOCK_IR_NEC_BIT_COUNT)
      {
        DockIr_PublishNecFrame(channel, now_ms);
      }
      else
      {
        channel->decode_state = DOCK_IR_DECODE_WAIT_BIT_LOW;
      }
      break;

    default:
      DockIr_ResetDecoder(channel);
      break;
  }
}

static bool DockIr_PinToSensor(uint16_t gpio_pin, DockIrSensor *sensor)
{
  if (sensor == NULL)
  {
    return false;
  }

  switch (gpio_pin)
  {
    case DOCK_IR_LEFT_PIN:
      *sensor = DOCK_IR_SENSOR_LEFT;
      return true;

    case DOCK_IR_CENTER_PIN:
      *sensor = DOCK_IR_SENSOR_CENTER;
      return true;

    case DOCK_IR_RIGHT_PIN:
      *sensor = DOCK_IR_SENSOR_RIGHT;
      return true;

    default:
      return false;
  }
}

static uint16_t DockIr_SensorPin(DockIrSensor sensor)
{
  switch (sensor)
  {
    case DOCK_IR_SENSOR_LEFT:
      return DOCK_IR_LEFT_PIN;
    case DOCK_IR_SENSOR_CENTER:
      return DOCK_IR_CENTER_PIN;
    case DOCK_IR_SENSOR_RIGHT:
      return DOCK_IR_RIGHT_PIN;
    default:
      return 0U;
  }
}

static void DockIr_HandleEdge(DockIrSensor sensor)
{
  DockIrChannelState *channel;
  uint16_t gpio_pin;
  uint32_t now_cycles;
  uint32_t elapsed_cycles;
  uint32_t duration_us;
  bool current_level_low;
  bool previous_level_low;

  if (!dock_ir_started || (sensor >= DOCK_IR_SENSOR_COUNT) ||
      (dock_ir_cycles_per_us == 0U))
  {
    return;
  }

  gpio_pin = DockIr_SensorPin(sensor);
  if (gpio_pin == 0U)
  {
    return;
  }

  channel = &dock_ir_channels[sensor];
  now_cycles = DWT->CYCCNT;
  current_level_low =
      HAL_GPIO_ReadPin(DOCK_IR_GPIO_PORT, gpio_pin) == GPIO_PIN_RESET;

  /* 重复状态不会构成真正的边沿，忽略可能的毛刺/重复挂起。 */
  if (channel->last_edge_valid &&
      (current_level_low == channel->last_level_low))
  {
    return;
  }

  channel->edge_count++;
  dock_ir_sequence++;

  if (!channel->last_edge_valid)
  {
    channel->last_edge_cycles = now_cycles;
    channel->last_level_low = current_level_low;
    channel->last_edge_valid = true;
    return;
  }

  elapsed_cycles = now_cycles - channel->last_edge_cycles;
  duration_us = elapsed_cycles / dock_ir_cycles_per_us;
  previous_level_low = channel->last_level_low;
  channel->last_edge_cycles = now_cycles;
  channel->last_level_low = current_level_low;

  DockIr_ProcessDuration(channel, previous_level_low, duration_us,
                         HAL_GetTick());
}

bool DockIr_Start(void)
{
  GPIO_InitTypeDef gpio = {0};

  if (dock_ir_started)
  {
    return false;
  }

  SystemCoreClockUpdate();
  dock_ir_cycles_per_us = SystemCoreClock / UINT32_C(1000000);
  if (dock_ir_cycles_per_us == 0U)
  {
    return false;
  }

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  __HAL_RCC_GPIOF_CLK_ENABLE();
  gpio.Pin = DOCK_IR_ALL_PINS;
  gpio.Mode = GPIO_MODE_IT_RISING_FALLING;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DOCK_IR_GPIO_PORT, &gpio);

  memset(dock_ir_channels, 0, sizeof(dock_ir_channels));
  for (uint32_t index = 0U; index < (uint32_t)DOCK_IR_SENSOR_COUNT; ++index)
  {
    uint16_t pin = DockIr_SensorPin((DockIrSensor)index);
    dock_ir_channels[index].decode_state = DOCK_IR_DECODE_WAIT_LEADER_LOW;
    dock_ir_channels[index].last_level_low =
        HAL_GPIO_ReadPin(DOCK_IR_GPIO_PORT, pin) == GPIO_PIN_RESET;
  }
  dock_ir_sequence = 0U;

  __HAL_GPIO_EXTI_CLEAR_IT(DOCK_IR_ALL_PINS);
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 6U, 0U);
  dock_ir_started = true;
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
  return true;
}

void DockIr_Stop(void)
{
  if (!dock_ir_started)
  {
    return;
  }

  HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);
  dock_ir_started = false;
  __HAL_GPIO_EXTI_CLEAR_IT(DOCK_IR_ALL_PINS);
  HAL_GPIO_DeInit(DOCK_IR_GPIO_PORT, DOCK_IR_ALL_PINS);
  memset(dock_ir_channels, 0, sizeof(dock_ir_channels));
  dock_ir_sequence = 0U;
}

bool DockIr_GetSnapshot(DockIrSnapshot *snapshot)
{
  DockIrChannelState states[DOCK_IR_SENSOR_COUNT];
  uint32_t sequence;
  uint32_t now_ms;
  uint32_t primask;

  if ((snapshot == NULL) || !dock_ir_started)
  {
    return false;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  memcpy(states, dock_ir_channels, sizeof(states));
  sequence = dock_ir_sequence;
  if (primask == 0U)
  {
    __enable_irq();
  }

  memset(snapshot, 0, sizeof(*snapshot));
  snapshot->sequence = sequence;
  now_ms = HAL_GetTick();

  for (uint32_t index = 0U; index < (uint32_t)DOCK_IR_SENSOR_COUNT; ++index)
  {
    DockIrChannelSnapshot *out = &snapshot->channel[index];
    const DockIrChannelState *in = &states[index];

    out->edge_count = in->edge_count;
    out->valid_frame_count = in->valid_frame_count;
    out->repeat_frame_count = in->repeat_frame_count;
    out->decode_error_count = in->decode_error_count;
    out->last_low_us = in->last_low_us;
    out->last_high_us = in->last_high_us;
    out->raw_code = in->raw_code;
    out->address = in->address;
    out->command = in->command;
    out->level_low = in->last_level_low;
    out->frame_valid = in->frame_valid;

    if (in->frame_valid)
    {
      out->last_frame_age_ms = now_ms - in->last_frame_ms;
      out->active = out->last_frame_age_ms <= DOCK_IR_ACTIVE_TIMEOUT_MS;
    }
    else
    {
      out->last_frame_age_ms = UINT32_MAX;
      out->active = false;
    }

    if (out->active)
    {
      snapshot->active_mask |= (uint8_t)(UINT8_C(1) << index);
    }
  }

  return true;
}

/**
 * @brief EXTI6/7/8 共用的中断入口。
 *
 * 该函数由 DockIr 驱动提供，因此只要链接 dock_ir.c 就不需要修改 CubeMX
 * 生成的 stm32h7xx_it.c。当前项目尚未把 EXTI5/9 分配给其他业务。
 */
void EXTI9_5_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(DOCK_IR_LEFT_PIN);
  HAL_GPIO_EXTI_IRQHandler(DOCK_IR_CENTER_PIN);
  HAL_GPIO_EXTI_IRQHandler(DOCK_IR_RIGHT_PIN);
}

/** @brief HAL EXTI 回调，只处理 PF6/PF7/PF8 对应的三条回仓红外输入。 */
void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
  DockIrSensor sensor;

  if (DockIr_PinToSensor(gpio_pin, &sensor))
  {
    DockIr_HandleEdge(sensor);
  }
}
