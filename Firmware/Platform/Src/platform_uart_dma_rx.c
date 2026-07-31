#include "platform_uart_dma_rx.h"

#include <string.h>

#include "main.h"

#define PLATFORM_UART_DMA_RX_MAX_INSTANCES 4U

_Static_assert((PLATFORM_UART_DMA_RX_MAX_INSTANCES > 0U),
               "at least one UART DMA RX instance is required");

static PlatformUartDmaRx *registered_instances[PLATFORM_UART_DMA_RX_MAX_INSTANCES];

static PlatformUartDmaRx *PlatformUartDmaRx_FindByUart(UART_HandleTypeDef *huart)
{
  for (uint32_t index = 0U; index < PLATFORM_UART_DMA_RX_MAX_INSTANCES; ++index)
  {
    PlatformUartDmaRx *instance = registered_instances[index];

    if ((instance != NULL) && (instance->huart == huart))
    {
      return instance;
    }
  }

  return NULL;
}

static bool PlatformUartDmaRx_Register(PlatformUartDmaRx *instance)
{
  for (uint32_t index = 0U; index < PLATFORM_UART_DMA_RX_MAX_INSTANCES; ++index)
  {
    if (registered_instances[index] == instance)
    {
      return true;
    }
  }

  for (uint32_t index = 0U; index < PLATFORM_UART_DMA_RX_MAX_INSTANCES; ++index)
  {
    if (registered_instances[index] == NULL)
    {
      registered_instances[index] = instance;
      return true;
    }
  }

  return false;
}

static void PlatformUartDmaRx_ResetState(PlatformUartDmaRx *instance)
{
  if (instance == NULL)
  {
    return;
  }

  DmaRingCursor_Reset(&instance->cursor);
  instance->pending_errors = 0U;
}

static bool PlatformUartDmaRx_StartDma(PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || (instance->huart == NULL) ||
      (instance->dma_buffer == NULL) || (instance->dma_buffer_size == 0U))
  {
    return false;
  }

  return HAL_UARTEx_ReceiveToIdle_DMA(instance->huart, instance->dma_buffer,
                                      instance->dma_buffer_size) == HAL_OK;
}

bool PlatformUartDmaRx_Init(PlatformUartDmaRx *instance,
                            UART_HandleTypeDef *huart,
                            uint8_t *dma_buffer,
                            uint16_t dma_buffer_size,
                            uint32_t data_signal,
                            uint32_t error_signal)
{
  if ((instance == NULL) || (huart == NULL) || (dma_buffer == NULL) ||
      (dma_buffer_size == 0U) ||
      ((dma_buffer_size & (uint16_t)(dma_buffer_size - 1U)) != 0U) ||
      (data_signal == 0U) || (error_signal == 0U))
  {
    return false;
  }

  if (instance->initialized)
  {
    return (instance->huart == huart) &&
           (instance->dma_buffer == dma_buffer) &&
           (instance->dma_buffer_size == dma_buffer_size) &&
           (instance->data_signal == data_signal) &&
           (instance->error_signal == error_signal);
  }

  if (!DmaRingCursor_Init(&instance->cursor, dma_buffer_size))
  {
    return false;
  }

  instance->huart = huart;
  instance->dma_buffer = dma_buffer;
  instance->dma_buffer_size = dma_buffer_size;
  instance->owner_task = NULL;
  instance->data_signal = data_signal;
  instance->error_signal = error_signal;
  instance->pending_errors = 0U;
  instance->started = false;
  instance->initialized = true;
  return PlatformUartDmaRx_Register(instance);
}

bool PlatformUartDmaRx_Start(PlatformUartDmaRx *instance,
                             osThreadId_t owner_task)
{
  if ((instance == NULL) || !instance->initialized || (owner_task == NULL))
  {
    return false;
  }

  instance->owner_task = owner_task;
  PlatformUartDmaRx_ResetState(instance);
  if (!PlatformUartDmaRx_StartDma(instance))
  {
    instance->started = false;
    return false;
  }

  instance->started = true;
  return true;
}

bool PlatformUartDmaRx_Recover(PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || !instance->initialized ||
      (instance->owner_task == NULL))
  {
    return false;
  }

  (void)HAL_UART_AbortReceive(instance->huart);
  __HAL_UART_CLEAR_FLAG(instance->huart, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                           UART_CLEAR_NEF | UART_CLEAR_OREF |
                                           UART_CLEAR_IDLEF);
  PlatformUartDmaRx_ResetState(instance);
  instance->started = PlatformUartDmaRx_StartDma(instance);
  return instance->started;
}

bool PlatformUartDmaRx_ReconfigureBaud(PlatformUartDmaRx *instance,
                                       uint32_t baudrate)
{
  bool was_started;

  if ((instance == NULL) || !instance->initialized || (baudrate == 0U))
  {
    return false;
  }

  was_started = instance->started;
  if (was_started)
  {
    (void)HAL_UART_AbortReceive(instance->huart);
  }

  PlatformUartDmaRx_ResetState(instance);
  instance->started = false;

  (void)HAL_UART_DeInit(instance->huart);
  instance->huart->Init.BaudRate = baudrate;
  if (HAL_UART_Init(instance->huart) != HAL_OK)
  {
    return false;
  }

  if (instance->owner_task != NULL)
  {
    instance->started = PlatformUartDmaRx_StartDma(instance);
    return instance->started;
  }

  return true;
}

size_t PlatformUartDmaRx_Available(const PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || !instance->initialized)
  {
    return 0U;
  }

  __DMB();
  return DmaRingCursor_Available(&instance->cursor);
}

bool PlatformUartDmaRx_Peek(const PlatformUartDmaRx *instance, size_t offset,
                            uint8_t *value)
{
  size_t index;

  if ((instance == NULL) || !instance->initialized || (value == NULL) ||
      (offset >= PlatformUartDmaRx_Available(instance)))
  {
    return false;
  }

  index = DmaRingCursor_PhysicalIndex(&instance->cursor, offset);
  *value = instance->dma_buffer[index];
  return true;
}

bool PlatformUartDmaRx_GetSpans(const PlatformUartDmaRx *instance,
                                size_t offset, size_t length,
                                const uint8_t **first, size_t *first_length,
                                const uint8_t **second, size_t *second_length)
{
  size_t available;
  size_t start;
  size_t first_size;

  if ((instance == NULL) || !instance->initialized || (first == NULL) ||
      (first_length == NULL) || (second == NULL) || (second_length == NULL))
  {
    return false;
  }

  available = PlatformUartDmaRx_Available(instance);
  if ((offset > available) || (length > (available - offset)))
  {
    return false;
  }

  start = DmaRingCursor_PhysicalIndex(&instance->cursor, offset);
  first_size = instance->dma_buffer_size - start;
  if (first_size > length)
  {
    first_size = length;
  }

  *first = &instance->dma_buffer[start];
  *first_length = first_size;
  *second = instance->dma_buffer;
  *second_length = length - first_size;
  return true;
}

bool PlatformUartDmaRx_Consume(PlatformUartDmaRx *instance, size_t length)
{
  if ((instance == NULL) || !instance->initialized)
  {
    return false;
  }

  return DmaRingCursor_Consume(&instance->cursor, length);
}

bool PlatformUartDmaRx_TrimOverrun(PlatformUartDmaRx *instance,
                                   size_t *dropped_bytes)
{
  if ((instance == NULL) || !instance->initialized || (dropped_bytes == NULL))
  {
    return false;
  }

  __DMB();
  return DmaRingCursor_TrimOverrun(&instance->cursor, dropped_bytes);
}

uint32_t PlatformUartDmaRx_TakeErrors(PlatformUartDmaRx *instance)
{
  uint32_t errors;
  uint32_t primask;

  if ((instance == NULL) || !instance->initialized)
  {
    return 0U;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  errors = instance->pending_errors;
  instance->pending_errors = 0U;
  __DMB();
  if (primask == 0U)
  {
    __enable_irq();
  }

  return errors;
}

bool PlatformUartDmaRx_ErrorRequiresRecovery(uint32_t errors)
{
  return (errors & (HAL_UART_ERROR_ORE | HAL_UART_ERROR_DMA)) != 0U;
}

static void PlatformUartDmaRx_HandleRxEvent(UART_HandleTypeDef *huart,
                                           uint16_t size)
{
  PlatformUartDmaRx *instance = PlatformUartDmaRx_FindByUart(huart);
  uint16_t delta = 0U;

  if (instance == NULL)
  {
    return;
  }

  __DMB();
  if (!DmaRingCursor_RecordPosition(&instance->cursor, size, &delta))
  {
    instance->pending_errors |= HAL_UART_ERROR_DMA;
    if (instance->owner_task != NULL)
    {
      (void)osThreadFlagsSet(instance->owner_task, instance->error_signal);
    }
    return;
  }

  if ((delta != 0U) && (instance->owner_task != NULL))
  {
    (void)osThreadFlagsSet(instance->owner_task, instance->data_signal);
  }
}

static void PlatformUartDmaRx_HandleError(UART_HandleTypeDef *huart)
{
  PlatformUartDmaRx *instance = PlatformUartDmaRx_FindByUart(huart);

  if (instance == NULL)
  {
    return;
  }

  instance->pending_errors |= huart->ErrorCode;
  if (instance->owner_task != NULL)
  {
    (void)osThreadFlagsSet(instance->owner_task, instance->error_signal);
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  PlatformUartDmaRx_HandleRxEvent(huart, size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  PlatformUartDmaRx_HandleError(huart);
}
