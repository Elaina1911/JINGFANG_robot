/**
 * @file communication_codec_host_stubs.c
 * @brief 通信编解码测试所需的任务、UART 和业务边界替身。
 *
 * 编解码测试只关注 communication.c 的纯数据转换函数。这里的桩实现明确
 * 阻断任务创建、PWM 状态和串口发送，避免测试误把平台行为当成编解码结果。
 */
#include "cmsis_os2.h"
#include "stm32h7xx_hal.h"
#include "usart.h"

#include "chassis_command.h"
#include "chassis_protocol.h"
#include "communication_internal.h"
#include "robot_state.h"

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart8;
static int tx_semaphore_token;

/** @brief 主机测试中不执行真实 UART 发送。 */
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart,
                                    uint8_t *data,
                                    uint16_t length,
                                    uint32_t timeout_ms)
{
  (void)huart;
  (void)data;
  (void)length;
  (void)timeout_ms;
  return HAL_OK;
}

/** @brief 主机测试立即完成 TX DMA，直接触发完成回调。 */
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                        uint8_t *data,
                                        uint16_t length)
{
  (void)data;
  (void)length;
  HAL_UART_TxCpltCallback(huart);
  return HAL_OK;
}

/** @brief 主机测试中的 DMA 中止替身。 */
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *huart)
{
  (void)huart;
  return HAL_OK;
}

osSemaphoreId_t osSemaphoreNew(uint32_t max_count, uint32_t initial_count,
                               const osSemaphoreAttr_t *attributes)
{
  (void)max_count;
  (void)attributes;
  tx_semaphore_token = (initial_count != 0U) ? 1 : 0;
  return &tx_semaphore_token;
}

osStatus_t osSemaphoreAcquire(osSemaphoreId_t semaphore_id, uint32_t timeout)
{
  (void)timeout;
  if ((semaphore_id == NULL) || (tx_semaphore_token == 0))
  {
    return osError;
  }
  tx_semaphore_token = 0;
  return osOK;
}

osStatus_t osSemaphoreRelease(osSemaphoreId_t semaphore_id)
{
  if (semaphore_id == NULL)
  {
    return osError;
  }
  tx_semaphore_token = 1;
  return osOK;
}

/** @brief 通信测试使用固定本地时钟，避免依赖 HAL tick。 */
uint32_t Platform_TimeMilliseconds(void)
{
  return 0U;
}

/** @brief 编解码测试使用 1:1 的毫秒到 tick 换算，避免链接真实 RTOS。 */
uint32_t Platform_MillisecondsToKernelTicks(uint32_t milliseconds)
{
  return (milliseconds == 0U) ? 1U : milliseconds;
}

/** @brief 编解码测试不启动任何 RTOS 线程。 */
osThreadId_t osThreadNew(void (*func)(void *argument),
                         void *argument,
                         const osThreadAttr_t *attributes)
{
  (void)func;
  (void)argument;
  (void)attributes;
  return (osThreadId_t)0x1U;
}

/** @brief communication.c 的协议事件路径使用的命令处理替身。 */
bool Communication_HandleCommandFrame(const ChassisProtocolEvent *event,
                                      uint32_t now_ms)
{
  (void)event;
  (void)now_ms;
  return false;
}

/** @brief 编解码测试不生成 ACK 请求判断。 */
bool Communication_FrameHasAckRequest(const ChassisProtocolFrameView *frame)
{
  (void)frame;
  return false;
}

/** @brief 编解码测试不发送 NACK。 */
bool Communication_SendNack(uint8_t ref_type,
                            uint8_t ref_seq,
                            uint8_t status,
                            uint32_t detail)
{
  (void)ref_type;
  (void)ref_seq;
  (void)status;
  (void)detail;
  return true;
}

/** @brief 启动状态初始化中的 mailbox 清零替身。 */
void ChassisCommandMailbox_Reset(void)
{
}

/** @brief 编解码测试不向控制任务发布命令。 */
void Communication_PublishCommand(void)
{
}

/** @brief 命令超时更新在编解码测试中视为成功。 */
bool RobotState_SetCommandTimeout(uint32_t command_timeout_ms)
{
  return command_timeout_ms != 0U;
}

/** @brief communication.c 的任务入口替身，避免链接正式通信任务。 */
void Communication_Task(void *argument)
{
  (void)argument;
}
