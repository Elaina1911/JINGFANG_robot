/**
 * @file communication.c
 * @brief 上位机通信服务的公共状态、编解码辅助和协议事件入口。
 *
 * DMA 接收与任务循环位于 communication_rx.c，命令、参数和遥测分别由独立
 * 文件处理。本文件维护共享 CommunicationContext，并提供统一的帧发送入口。
 */
#include "communication.h"

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "app_config.h"
#include "cmsis_os2.h"
#include "chassis_command_mailbox.h"
#include "chassis_protocol.h"
#include "communication_internal.h"
#include "platform.h"
#include "platform_communication_uart.h"
#include "robot_state.h"

#define COMMUNICATION_TASK_STACK_SIZE        4096U
#define COMMUNICATION_TX_TIMEOUT_MS            10U

#if defined(__GNUC__)
__attribute__((section(".dma_buffer.communication_tx"), aligned(32)))
#endif
static uint8_t communication_tx_buffer[CHASSIS_PROTOCOL_MAX_FRAME_LENGTH];
static osSemaphoreId_t communication_tx_done;

typedef struct
{
  uint32_t valid_frames;
  uint32_t length_errors;
  uint32_t crc_errors;
  uint32_t version_errors;
  uint32_t uart_error_events;
  uint32_t dma_overrun_bytes;
} CommunicationStatsAtomic;

CommunicationContext communication_context;
static CommunicationStatsAtomic communication_stats;
static osThreadId_t communication_task;
_Atomic uint32_t communication_uart_error_events;
_Atomic uint32_t communication_dma_overrun_bytes;

const ChassisKinematicsConfig communication_kinematics = {
    .wheel_circumference_mm = APP_WHEEL_CIRCUMFERENCE_MM,
    .track_width_mm = APP_TRACK_WIDTH_MM};


/** @brief 将无符号 16 位值按小端序写入两个字节。 */
void Communication_WriteU16Le(uint8_t *buffer, uint16_t value)
{
  buffer[0] = (uint8_t)(value & UINT16_C(0x00FF));
  buffer[1] = (uint8_t)(value >> 8U);
}

/** @brief 保持二进制补码位型，将有符号 16 位值按小端序写入。 */
void Communication_WriteI16Le(uint8_t *buffer, int16_t value)
{
  Communication_WriteU16Le(buffer, (uint16_t)value);
}

/** @brief 将无符号 32 位值按小端序写入四个字节。 */
void Communication_WriteU32Le(uint8_t *buffer, uint32_t value)
{
  buffer[0] = (uint8_t)(value & UINT32_C(0x000000FF));
  buffer[1] = (uint8_t)((value >> 8U) & UINT32_C(0xFF));
  buffer[2] = (uint8_t)((value >> 16U) & UINT32_C(0xFF));
  buffer[3] = (uint8_t)(value >> 24U);
}

/** @brief 保持二进制补码位型，将有符号 32 位值按小端序写入。 */
void Communication_WriteI32Le(uint8_t *buffer, int32_t value)
{
  Communication_WriteU32Le(buffer, (uint32_t)value);
}

/** @brief 将毫秒时间差钳位到协议 U16 可表示的 0..65535。 */
uint32_t Communication_ClampElapsedToU16(uint32_t value)
{
  return (value > UINT16_MAX) ? UINT16_MAX : value;
}

/**
 * @brief 计算异步发布快照相对于本次遥测时刻的年龄。
 *
 * 通信任务可能先读取 now_ms，随后被控制任务抢占；控制任务发布的新快照时间
 * 会比旧 now_ms 晚几个 tick。直接做无符号减法会下溢并被钳位为 65535，故这里
 * 使用回绕安全的有符号差值，并把这种正常并发窗口视为 0 ms。
 */
uint16_t Communication_ComputeSampleAgeMs(uint32_t now_ms,
                                          uint32_t sample_time_ms)
{
  int32_t elapsed_ms = (int32_t)(now_ms - sample_time_ms);

  if (elapsed_ms <= 0)
  {
    return 0U;
  }
  return (uint16_t)Communication_ClampElapsedToU16((uint32_t)elapsed_ms);
}

/** @brief 饱和转换 int32_t 到 int16_t，避免定点遥测窄化回绕。 */
int16_t Communication_ClampInt32ToI16(int32_t value)
{
  if (value < INT16_MIN)
  {
    return INT16_MIN;
  }
  if (value > INT16_MAX)
  {
    return INT16_MAX;
  }
  return (int16_t)value;
}

/** @brief 按给定比例将浮点物理量四舍五入为有符号 32 位定点值。 */
int32_t Communication_RoundFloatToI32(float value, float scale)
{
  float scaled;

  scaled = value * scale;
  return (scaled >= 0.0f) ? (int32_t)(scaled + 0.5f) : (int32_t)(scaled - 0.5f);
}


/**
 * @brief 分配一个遥测序号、编码完整协议帧并经选定通信 UART 发送。
 *
 * 发送使用任务上下文 10 ms 有限超时，避免链路异常永久阻塞通信任务。序号在
 * 每次编码尝试前递增，发送失败可能造成序号空洞，但不会复用旧遥测序号。
 */
bool Communication_SendFrame(uint8_t type,
                             uint8_t flags,
                             const uint8_t *payload,
                             uint16_t payload_length)
{
  size_t frame_length = 0U;

  if (!ChassisProtocol_EncodeFrame(CHASSIS_PROTOCOL_VERSION, type,
                                    communication_context.telemetry_sequence++,
                                    flags, payload, payload_length,
                                    communication_tx_buffer,
                                    sizeof(communication_tx_buffer),
                                    &frame_length) ||
      (communication_tx_done == NULL))
  {
    return false;
  }

  /* 只有通信任务发送，因此单一静态缓冲区足以覆盖 DMA 生命周期。 */
  while (osSemaphoreAcquire(communication_tx_done, 0U) == osOK)
  {
  }
  if (HAL_UART_Transmit_DMA(PlatformCommunicationUart_Handle(),
                            communication_tx_buffer,
                            (uint16_t)frame_length) != HAL_OK)
  {
    return false;
  }

  if (osSemaphoreAcquire(communication_tx_done,
                         Platform_MillisecondsToKernelTicks(
                           COMMUNICATION_TX_TIMEOUT_MS)) != osOK)
  {
    (void)HAL_UART_AbortTransmit(PlatformCommunicationUart_Handle());
    return false;
  }
  return true;
}

/** @brief 通信 UART TX DMA 完成回调；ISR 只释放发送完成信号量。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((huart == PlatformCommunicationUart_Handle()) &&
      (communication_tx_done != NULL))
  {
    (void)osSemaphoreRelease(communication_tx_done);
  }
}


/** @brief 发送带 MCU 时间戳、类型、属性标志和原始值的 PARAM_VALUE 响应。 */
bool Communication_SendParamValue(uint16_t param_id,
                                  uint8_t value_type,
                                  uint8_t flags,
                                  uint32_t value_raw)
{
  uint8_t payload[12];

  Communication_WriteU32Le(&payload[0], Platform_TimeMilliseconds());
  Communication_WriteU16Le(&payload[4], param_id);
  payload[6] = value_type;
  payload[7] = flags;
  Communication_WriteU32Le(&payload[8], value_raw);
  return Communication_SendFrame(CHASSIS_PROTOCOL_PARAM_VALUE,
                                 CHASSIS_PROTOCOL_FLAG_RESPONSE,
                                 payload, sizeof(payload));
}

/** @brief 从可能跨环的 payload 中读取 U8 字段。 */
bool Communication_ReadU8(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint8_t *value)
{
  if (frame == NULL)
  {
    return false;
  }

  return ChassisProtocol_ReadU8(frame->payload, frame->payload_span_count,
                                offset, value);
}

/** @brief 从可能跨环的 payload 中读取小端 I16 字段。 */
bool Communication_ReadI16(const ChassisProtocolFrameView *frame,
                            size_t offset,
                            int16_t *value)
{
  if (frame == NULL)
  {
    return false;
  }

  return ChassisProtocol_ReadI16Le(frame->payload, frame->payload_span_count,
                                   offset, value);
}

/** @brief 从可能跨环的 payload 中读取小端 U16 字段。 */
bool Communication_ReadU16(const ChassisProtocolFrameView *frame,
                            size_t offset,
                            uint16_t *value)
{
  if (frame == NULL)
  {
    return false;
  }

  return ChassisProtocol_ReadU16Le(frame->payload, frame->payload_span_count,
                                   offset, value);
}

/** @brief 从可能跨环的 payload 中读取小端 U32 字段。 */
bool Communication_ReadU32(const ChassisProtocolFrameView *frame,
                            size_t offset,
                            uint32_t *value)
{
  if (frame == NULL)
  {
    return false;
  }

  return ChassisProtocol_ReadU32Le(frame->payload, frame->payload_span_count,
                                   offset, value);
}

/** @brief 从可能跨环的 payload 中读取小端 U64 字段。 */
bool Communication_ReadU64(const ChassisProtocolFrameView *frame,
                            size_t offset,
                            uint64_t *value)
{
  if (frame == NULL)
  {
    return false;
  }

  return ChassisProtocol_ReadU64Le(frame->payload, frame->payload_span_count,
                                   offset, value);
}



/** @brief 同步更新通信服务与 RobotState 使用的命令超时毫秒数。 */
bool Communication_SetCommandTimeout(uint32_t command_timeout_ms)
{
  if (command_timeout_ms == 0U)
  {
    return false;
  }

  communication_context.command_timeout_ms = command_timeout_ms;
  return RobotState_SetCommandTimeout(command_timeout_ms);
}

/** @brief 更新遥测周期，并从当前时刻重新安排下一截止时间。 */
void Communication_SetPeriod(uint32_t *period_ms,
                             uint32_t *next_due_ms,
                             uint32_t now_ms,
                             uint32_t new_period_ms)
{
  if ((period_ms == NULL) || (next_due_ms == NULL) || (new_period_ms == 0U))
  {
    return;
  }

  *period_ms = new_period_ms;
  *next_due_ms = now_ms + new_period_ms;
}


/** @brief 限制接收方向只分发上位机命令，拒绝回环的遥测/响应类型。 */
static bool Communication_IsValidCommandType(uint8_t type)
{
  return ChassisProtocol_IsCommandType(type);
}



/**
 * @brief 接收解析器同步事件，累计统计并分发命令或错误响应。
 *
 * CRC/版本错误不发送 NACK，因为帧身份本身不可信；固定长度错误若带 ACK_REQ
 * 则返回期望长度。未知或方向错误的完整 TYPE 返回 UNKNOWN_TYPE。
 */
void Communication_HandleProtocolEvent(const ChassisProtocolEvent *event,
                                       void *context)
{
  CommunicationFrameContext *frame_context = (CommunicationFrameContext *)context;
  uint32_t now_ms;

  if (frame_context == NULL)
  {
    return;
  }

  now_ms = frame_context->now_ms;

  switch (event->type)
  {
    case CHASSIS_PROTOCOL_EVENT_FRAME:
      atomic_fetch_add_explicit(&communication_stats.valid_frames, 1U,
                                memory_order_relaxed);
      if (event->frame.known_type &&
          Communication_IsValidCommandType(event->frame.type))
      {
        (void)Communication_HandleCommandFrame(event, now_ms);
      }
      else if (Communication_FrameHasAckRequest(&event->frame))
      {
        (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                     CHASSIS_PROTOCOL_STATUS_UNKNOWN_TYPE, 0U);
      }
      break;

    case CHASSIS_PROTOCOL_EVENT_LENGTH_ERROR:
      atomic_fetch_add_explicit(&communication_stats.length_errors, 1U,
                                memory_order_relaxed);
      if (Communication_FrameHasAckRequest(&event->frame))
      {
        (void)Communication_SendNack(event->frame.type, event->frame.sequence,
                                     CHASSIS_PROTOCOL_STATUS_BAD_LENGTH,
                                     event->frame.expected_payload_length);
      }
      break;

    case CHASSIS_PROTOCOL_EVENT_CRC_ERROR:
      atomic_fetch_add_explicit(&communication_stats.crc_errors, 1U,
                                memory_order_relaxed);
      break;

    case CHASSIS_PROTOCOL_EVENT_VERSION_ERROR:
      atomic_fetch_add_explicit(&communication_stats.version_errors, 1U,
                                memory_order_relaxed);
      break;
  }
}


/**
 * @brief 建立通信服务的安全初态和全部遥测截止时间。
 *
 * 初态为 STANDBY、motion_armed=false、零速度且无有效历史命令；随后复位命令
 * mailbox 并发布一次禁用快照，确保控制任务不会继承启动前的内存内容。
 */
static void Communication_InitializeState(uint32_t now_ms)
{
  (void)memset(&communication_context.command, 0,
               sizeof(communication_context.command));
  communication_context.command.enabled = false;
  communication_context.command.sample_time_ms = 0U;
  communication_context.command.twist.linear_mm_per_s = 0;
  communication_context.command.twist.angular_mrad_per_s = 0;
  communication_context.command.twist.linear_accel_mm_per_s2 = 0;
  communication_context.command.twist.angular_accel_mrad_per_s2 = 0;
  communication_context.command.twist.ttl_ms = 0U;
  communication_context.command.twist.flags = 0U;
  communication_context.telemetry_sequence = 0U;
  communication_context.current_mode = COMMUNICATION_MODE_STANDBY;
  communication_context.current_source = 1U;
  communication_context.motion_armed = false;
  communication_context.time_sync_valid = false;
  communication_context.last_time_sync_unix_ms = 0U;
  communication_context.time_sync_valid_until_ms = 0U;
  communication_context.command_timeout_ms = APP_COMMAND_TIMEOUT_MS;
  communication_context.telemetry_base_period_ms = APP_TELEMETRY_BASE_STATE_PERIOD_MS;
  communication_context.telemetry_wheel_period_ms = APP_TELEMETRY_WHEEL_ODOM_PERIOD_MS;
  communication_context.telemetry_imu_period_ms = APP_TELEMETRY_IMU_PERIOD_MS;
  communication_context.telemetry_tof_period_ms = APP_TELEMETRY_TOF_PERIOD_MS;
  communication_context.next_battery_ms = now_ms + APP_TELEMETRY_BATTERY_PERIOD_MS;
  communication_context.next_base_state_ms = now_ms +
      communication_context.telemetry_base_period_ms;
  communication_context.next_wheel_odom_ms = now_ms +
      communication_context.telemetry_wheel_period_ms;
  communication_context.next_imu_ms = now_ms +
      communication_context.telemetry_imu_period_ms;
  communication_context.next_tof_ms = now_ms +
      communication_context.telemetry_tof_period_ms;
  communication_context.last_command_frame_ms = 0U;
  communication_context.last_command_frame_seq = 0U;
  communication_context.last_command_frame_valid = false;
  communication_context.kinematics = communication_kinematics;
  ChassisCommandMailbox_Reset();
  (void)RobotState_SetCommandTimeout(communication_context.command_timeout_ms);
  Communication_PublishCommand();
}


/**
 * @brief 初始化解析器、统计和共享状态，并创建 USART3 通信任务。
 * @param max_fragment_length 可接受的最大 payload，必须在协议上限内。
 * @return 已运行或成功创建任务时返回 true。
 */
bool Communication_Start(uint16_t max_fragment_length)
{
  static const osThreadAttr_t task_attributes = {
      .name = "communicationTask",
      .stack_size = COMMUNICATION_TASK_STACK_SIZE,
      .priority = osPriorityAboveNormal};
  uint32_t now_ms;

  if (communication_task != NULL)
  {
    return true;
  }

  if ((max_fragment_length == 0U) ||
      (max_fragment_length > CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH))
  {
    return false;
  }

  now_ms = Platform_TimeMilliseconds();
  communication_tx_done = osSemaphoreNew(1U, 0U, NULL);
  if (communication_tx_done == NULL)
  {
    return false;
  }
  Communication_InitializeState(now_ms);
  if (!ChassisProtocolParser_Init(&communication_context.parser,
                                  max_fragment_length))
  {
    return false;
  }

  atomic_store_explicit(&communication_stats.valid_frames, 0U,
                        memory_order_relaxed);
  atomic_store_explicit(&communication_stats.length_errors, 0U,
                        memory_order_relaxed);
  atomic_store_explicit(&communication_stats.crc_errors, 0U,
                        memory_order_relaxed);
  atomic_store_explicit(&communication_stats.version_errors, 0U,
                        memory_order_relaxed);
  atomic_store_explicit(&communication_uart_error_events, 0U,
                        memory_order_relaxed);
  atomic_store_explicit(&communication_dma_overrun_bytes, 0U,
                        memory_order_relaxed);

  communication_task = osThreadNew(Communication_Task, NULL,
                                   &task_attributes);
  communication_context.started = (communication_task != NULL);
  return communication_task != NULL;
}

/** @brief 原子读取有效帧、协议错误、UART 错误和 DMA 丢字节统计快照。 */
CommunicationStats Communication_GetStats(void)
{
  CommunicationStats stats;

  stats.valid_frames = atomic_load_explicit(&communication_stats.valid_frames,
                                            memory_order_relaxed);
  stats.length_errors = atomic_load_explicit(&communication_stats.length_errors,
                                             memory_order_relaxed);
  stats.crc_errors = atomic_load_explicit(&communication_stats.crc_errors,
                                          memory_order_relaxed);
  stats.version_errors = atomic_load_explicit(&communication_stats.version_errors,
                                              memory_order_relaxed);
  stats.uart_error_events = atomic_load_explicit(
      &communication_uart_error_events, memory_order_relaxed);
  stats.dma_overrun_bytes = atomic_load_explicit(
      &communication_dma_overrun_bytes, memory_order_relaxed);
  return stats;
}
