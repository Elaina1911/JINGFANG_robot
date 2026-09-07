/**
 * @file platform_uart_dma_rx.c
 * @brief 可复用 UART DMA circular + Idle/HT/TC 环形接收实现。
 *
 * DMA/中断侧只记录生产位置并通知拥有者任务，任务侧通过消费者游标读取。
 * 数据跨越缓冲区末尾时暴露为两个 span，协议层可直接解析而无需复制 payload。
 * 单生产者（ISR）与单消费者（任务）的共享字段在发布/读取游标处使用内存屏障。
 */
#include "platform_uart_dma_rx.h"

#include <string.h>

#include "main.h"

#define PLATFORM_UART_DMA_RX_MAX_INSTANCES 4U

_Static_assert((PLATFORM_UART_DMA_RX_MAX_INSTANCES > 0U),
               "at least one UART DMA RX instance is required");

/** HAL 全局 UART 回调到 DMA 接收实例的静态路由表。 */
static PlatformUartDmaRx *registered_instances[PLATFORM_UART_DMA_RX_MAX_INSTANCES];

/** @brief 根据 HAL UART 句柄查找应接收本次全局回调的 DMA 实例。 */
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

/** @brief 将实例加入 HAL 全局回调路由表；重复注册视为成功。 */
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

/** @brief 清空生产/消费游标和待处理错误，不改变 UART 绑定与任务绑定。 */
static void PlatformUartDmaRx_ResetState(PlatformUartDmaRx *instance)
{
  if (instance == NULL)
  {
    return;
  }

  DmaRingCursor_Reset(&instance->cursor);
  atomic_store_explicit(&instance->pending_errors, 0U,
                        memory_order_relaxed);
}

/** @brief 以 ReceiveToIdle DMA circular 模式启动底层接收。 */
static bool PlatformUartDmaRx_StartDma(PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || (instance->huart == NULL) ||
      (instance->dma_buffer == NULL) || (instance->dma_buffer_size == 0U))
  {
    return false;
  }

  /*
   * CubeMX 初始化 UART 后接收器已经工作，而 circular DMA 要到拥有者任务
   * 启动时才接管数据。若上位机在这段冷启动窗口内发送，RDR 以及 ORE/FE/NE
   * 等状态可能已经挂起。HAL_UARTEx_ReceiveToIdle_DMA() 不会清除这些旧状态，
   * 打开错误中断后可能立即中止刚启动的 DMA。因此每次启动（包括错误恢复）
   * 都先清除旧标志并冲掉 DMA 接管前的非可信字节。
   */
  __HAL_UART_CLEAR_FLAG(instance->huart,
                        UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_NEF |
                        UART_CLEAR_OREF | UART_CLEAR_RTOF |
                        UART_CLEAR_IDLEF);
  __HAL_UART_SEND_REQ(instance->huart, UART_RXDATA_FLUSH_REQUEST);
  instance->huart->ErrorCode = HAL_UART_ERROR_NONE;
  __DMB();

  return HAL_UARTEx_ReceiveToIdle_DMA(instance->huart, instance->dma_buffer,
                                      instance->dma_buffer_size) == HAL_OK;
}

/**
 * @brief 绑定 UART、DMA 缓冲区、拥有者通知位并初始化环形游标。
 *
 * 缓冲区容量必须是 2 的幂，便于消费者索引用掩码回绕。同一实例重复初始化时
 * 只有全部绑定参数一致才返回成功，避免运行中静默换绑外设。
 */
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
  atomic_store_explicit(&instance->pending_errors, 0U,
                        memory_order_relaxed);
  atomic_store_explicit(&instance->started, false, memory_order_relaxed);
  if (!PlatformUartDmaRx_Register(instance))
  {
    /* 注册表满时回滚绑定状态，避免后续调用误报 initialized。 */
    instance->huart = NULL;
    instance->dma_buffer = NULL;
    instance->dma_buffer_size = 0U;
    instance->owner_task = NULL;
    instance->data_signal = 0U;
    instance->error_signal = 0U;
    atomic_store_explicit(&instance->pending_errors, 0U,
                          memory_order_relaxed);
    atomic_store_explicit(&instance->started, false,
                          memory_order_relaxed);
    instance->initialized = false;
    return false;
  }

  instance->initialized = true;
  return true;
}

/** @brief 记录唯一消费者任务、清空旧数据，并开始 DMA circular 接收。 */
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
    atomic_store_explicit(&instance->started, false, memory_order_release);
    return false;
  }

  atomic_store_explicit(&instance->started, true, memory_order_release);
  return true;
}

/**
 * @brief 中止当前接收、清除 UART 错误标志、丢弃不可信缓存并重新启动 DMA。
 * @return DMA 重新启动成功时返回 true；失败时实例保持 stopped。
 */
bool PlatformUartDmaRx_Recover(PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || !instance->initialized ||
      (instance->owner_task == NULL))
  {
    return false;
  }

  (void)HAL_UART_AbortReceive(instance->huart);
  PlatformUartDmaRx_ResetState(instance);
  atomic_store_explicit(&instance->started,
                        PlatformUartDmaRx_StartDma(instance),
                        memory_order_release);
  return atomic_load_explicit(&instance->started, memory_order_acquire);
}

/**
 * @brief 在任务上下文中重配波特率，并按原绑定状态重新启动 DMA。
 * @note 切换期间旧波特率收到的字节会被丢弃；当前 IMU 固件不调用此接口。
 */
bool PlatformUartDmaRx_ReconfigureBaud(PlatformUartDmaRx *instance,
                                       uint32_t baudrate)
{
  bool was_started;

  if ((instance == NULL) || !instance->initialized || (baudrate == 0U))
  {
    return false;
  }

  was_started = atomic_load_explicit(&instance->started,
                                     memory_order_acquire);
  if (was_started)
  {
    (void)HAL_UART_AbortReceive(instance->huart);
  }

  PlatformUartDmaRx_ResetState(instance);
  atomic_store_explicit(&instance->started, false, memory_order_release);

  (void)HAL_UART_DeInit(instance->huart);
  instance->huart->Init.BaudRate = baudrate;
  if (HAL_UART_Init(instance->huart) != HAL_OK)
  {
    return false;
  }

  if (instance->owner_task != NULL)
  {
    atomic_store_explicit(&instance->started,
                          PlatformUartDmaRx_StartDma(instance),
                          memory_order_release);
    return atomic_load_explicit(&instance->started, memory_order_acquire);
  }

  return true;
}

/** @brief 获取当前未消费字节数；返回值最多为 DMA 环形缓冲区容量。 */
size_t PlatformUartDmaRx_Available(const PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || !instance->initialized)
  {
    return 0U;
  }

  /* 先观察 ISR 已发布的 producer 累计值，再读取 DMA 缓冲区内容。 */
  __DMB();
  return DmaRingCursor_Available(&instance->cursor);
}

/** @brief 读取消费者游标后指定偏移的一个字节，不推进游标。 */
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

/**
 * @brief 将一段可读区间映射为最多两个直接指向 DMA 缓冲区的 span。
 *
 * 若区间不跨缓冲区尾部，second_length 为 0；调用者必须在下一次 Consume 或
 * overrun 修剪前同步使用这些指针，不能跨任务长期保存。
 */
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

/** @brief 提交已处理字节并推进消费者累计游标，禁止消费超过 Available 的长度。 */
bool PlatformUartDmaRx_Consume(PlatformUartDmaRx *instance, size_t length)
{
  if ((instance == NULL) || !instance->initialized)
  {
    return false;
  }

  return DmaRingCursor_Consume(&instance->cursor, length);
}

/**
 * @brief 在生产者覆盖未消费数据后丢弃最旧字节，使消费者回到最新一圈。
 * @param[out] dropped_bytes 实际丢弃的字节数；未溢出时写 0。
 */
bool PlatformUartDmaRx_TrimOverrun(PlatformUartDmaRx *instance,
                                   size_t *dropped_bytes)
{
  if ((instance == NULL) || !instance->initialized || (dropped_bytes == NULL))
  {
    return false;
  }

  /* producer 可能刚在 ISR 中更新，修剪前必须观察到最新累计生产量。 */
  __DMB();
  return DmaRingCursor_TrimOverrun(&instance->cursor, dropped_bytes);
}

/**
 * @brief 原子地取出并清空 ISR 累计的 HAL UART 错误位。
 */
uint32_t PlatformUartDmaRx_TakeErrors(PlatformUartDmaRx *instance)
{
  if ((instance == NULL) || !instance->initialized)
  {
    return 0U;
  }

  return atomic_exchange_explicit(&instance->pending_errors, 0U,
                                  memory_order_acq_rel);
}

/**
 * @brief 判断错误集合是否要求重新启动 DMA 接收。
 *
 * HAL 在 DMAR 模式下会把 PE/NE/FE/ORE/RTO 等 UART 错误视为阻塞错误，
 * 自动结束当前接收并关闭 DMA 请求；平台层必须统一走任务上下文恢复，
 * 不能只处理 ORE/DMA，否则一次帧错误就会让 RX 静默停止。
 */
bool PlatformUartDmaRx_ErrorRequiresRecovery(uint32_t errors)
{
  const uint32_t recovery_errors = HAL_UART_ERROR_PE |
                                   HAL_UART_ERROR_NE |
                                   HAL_UART_ERROR_FE |
                                   HAL_UART_ERROR_ORE |
                                   HAL_UART_ERROR_DMA |
                                   HAL_UART_ERROR_RTO;

  return (errors & recovery_errors) != 0U;
}

/**
 * @brief 在 Idle、HT 或 TC 回调中发布新的 DMA 生产位置并唤醒消费者任务。
 *
 * size 是 HAL 给出的当前写入位置，RecordPosition 将环内位置转换为单调累计
 * producer。中断路径不扫描帧、不复制 payload，也不做任何阻塞操作。
 */
static void PlatformUartDmaRx_HandleRxEvent(UART_HandleTypeDef *huart,
                                           uint16_t size)
{
  PlatformUartDmaRx *instance = PlatformUartDmaRx_FindByUart(huart);
  uint16_t delta = 0U;

  if (instance == NULL)
  {
    return;
  }

  /* 确保 DMA 已写入的数据对任务可见后，再发布对应 producer 游标。 */
  __DMB();
  if (!DmaRingCursor_RecordPosition(&instance->cursor, size, &delta))
  {
    atomic_fetch_or_explicit(&instance->pending_errors, HAL_UART_ERROR_DMA,
                             memory_order_release);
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

/** @brief 累积 HAL 错误位并仅通过线程标志通知任务执行恢复。 */
static void PlatformUartDmaRx_HandleError(UART_HandleTypeDef *huart)
{
  PlatformUartDmaRx *instance = PlatformUartDmaRx_FindByUart(huart);

  if (instance == NULL)
  {
    return;
  }

  atomic_fetch_or_explicit(&instance->pending_errors, huart->ErrorCode,
                           memory_order_release);
  if (instance->owner_task != NULL)
  {
    (void)osThreadFlagsSet(instance->owner_task, instance->error_signal);
  }
}

/** @brief HAL UART DMA 接收事件入口，转发给已注册实例。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  PlatformUartDmaRx_HandleRxEvent(huart, size);
}

/** @brief HAL UART 错误入口；ISR 仅记录错误，不在此处重启外设。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  PlatformUartDmaRx_HandleError(huart);
}
