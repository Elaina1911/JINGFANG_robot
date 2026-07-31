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
UART_HandleTypeDef huart2;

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

/** @brief 通信测试使用固定本地时钟，避免依赖 HAL tick。 */
uint32_t Platform_TimeMilliseconds(void)
{
  return 0U;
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
