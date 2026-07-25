#include "platform_uart_rx.h"

#include "dma_ring_cursor.h"
#include "main.h"
#include "usart.h"

_Static_assert((PLATFORM_UART_RX_BUFFER_SIZE &
                (PLATFORM_UART_RX_BUFFER_SIZE - 1U)) == 0U,
               "UART RX DMA buffer size must be a power of two");
_Static_assert(PLATFORM_UART_RX_BUFFER_SIZE <= UINT16_MAX,
               "UART RX DMA buffer must fit the HAL size parameter");

#if defined(__GNUC__)
__attribute__((section(".dma_buffer.usart1_rx"), aligned(32)))
#endif
static uint8_t rx_dma_buffer[PLATFORM_UART_RX_BUFFER_SIZE];

static DmaRingCursor rx_cursor;
static volatile uint32_t pending_errors;
static osThreadId_t owner_task;

static void PlatformUartRx_ResetState(void)
{
  (void)DmaRingCursor_Init(&rx_cursor,
                           (uint16_t)PLATFORM_UART_RX_BUFFER_SIZE);
  pending_errors = 0U;
}

static bool PlatformUartRx_StartDma(void)
{
  return HAL_UARTEx_ReceiveToIdle_DMA(
             &huart1, rx_dma_buffer,
             (uint16_t)PLATFORM_UART_RX_BUFFER_SIZE) == HAL_OK;
}

bool PlatformUartRx_Start(osThreadId_t task)
{
  if (task == NULL)
  {
    return false;
  }

  owner_task = task;
  PlatformUartRx_ResetState();
  if (!PlatformUartRx_StartDma())
  {
    return false;
  }

  return true;
}

bool PlatformUartRx_Recover(void)
{
  if (owner_task == NULL)
  {
    return false;
  }

  (void)HAL_UART_AbortReceive(&huart1);
  __HAL_UART_CLEAR_FLAG(&huart1, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                    UART_CLEAR_NEF | UART_CLEAR_OREF |
                                    UART_CLEAR_IDLEF);
  PlatformUartRx_ResetState();
  return PlatformUartRx_StartDma();
}

size_t PlatformUartRx_Available(void)
{
  __DMB();
  return DmaRingCursor_Available(&rx_cursor);
}

bool PlatformUartRx_Peek(size_t offset, uint8_t *value)
{
  size_t index;

  if ((value == NULL) || (offset >= PlatformUartRx_Available()))
  {
    return false;
  }

  index = DmaRingCursor_PhysicalIndex(&rx_cursor, offset);
  *value = rx_dma_buffer[index];
  return true;
}

bool PlatformUartRx_GetSpans(size_t offset, size_t length,
                             const uint8_t **first, size_t *first_length,
                             const uint8_t **second, size_t *second_length)
{
  size_t available;
  size_t start;
  size_t first_size;

  if ((first == NULL) || (first_length == NULL) || (second == NULL) ||
      (second_length == NULL))
  {
    return false;
  }

  available = PlatformUartRx_Available();
  if ((offset > available) || (length > (available - offset)))
  {
    return false;
  }

  start = DmaRingCursor_PhysicalIndex(&rx_cursor, offset);
  first_size = PLATFORM_UART_RX_BUFFER_SIZE - start;
  if (first_size > length)
  {
    first_size = length;
  }

  *first = &rx_dma_buffer[start];
  *first_length = first_size;
  *second = rx_dma_buffer;
  *second_length = length - first_size;
  return true;
}

bool PlatformUartRx_Consume(size_t length)
{
  return DmaRingCursor_Consume(&rx_cursor, length);
}

bool PlatformUartRx_TrimOverrun(size_t *dropped_bytes)
{
  if (dropped_bytes == NULL)
  {
    return false;
  }

  __DMB();
  return DmaRingCursor_TrimOverrun(&rx_cursor, dropped_bytes);
}

uint32_t PlatformUartRx_TakeErrors(void)
{
  uint32_t errors;
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  errors = pending_errors;
  pending_errors = 0U;
  __DMB();
  if (primask == 0U)
  {
    __enable_irq();
  }

  return errors;
}

bool PlatformUartRx_ErrorRequiresRecovery(uint32_t errors)
{
  return (errors & (HAL_UART_ERROR_ORE | HAL_UART_ERROR_DMA)) != 0U;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  uint16_t delta;

  if (huart != &huart1)
  {
    return;
  }

  __DMB();
  if (DmaRingCursor_RecordPosition(&rx_cursor, size, &delta) &&
      (delta != 0U))
  {
    if (owner_task != NULL)
    {
      (void)osThreadFlagsSet(owner_task, PLATFORM_UART_RX_SIGNAL_DATA);
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart != &huart1)
  {
    return;
  }

  pending_errors |= huart->ErrorCode;
  if (owner_task != NULL)
  {
    (void)osThreadFlagsSet(owner_task, PLATFORM_UART_RX_SIGNAL_ERROR);
  }
}
