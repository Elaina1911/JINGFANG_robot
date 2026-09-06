/**
 * @file dock_ir_app.c
 * @brief PF6/PF7/PF8 三路回仓红外接收独立实机测试入口。
 *
 * 本测试不启动正式 App、底盘控制、电机 PWM、ToF、IMU 或上位机协议。
 * 只初始化 DockIr 驱动，并通过 USART3/PB10 输出三路 NEC 解码诊断。
 */
#include "app.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cmsis_os2.h"
#include "dock_ir.h"
#include "usart.h"

#define DOCK_IR_TEST_REPORT_PERIOD_MS 250U
#define DOCK_IR_TEST_UART_TIMEOUT_MS 20U

static void DockIrTest_Send(const char *text)
{
  size_t length;

  if (text == NULL)
  {
    return;
  }

  length = strlen(text);
  if ((length == 0U) || (length > UINT16_MAX))
  {
    return;
  }

  (void)HAL_UART_Transmit(&huart3,
                          (uint8_t *)(uintptr_t)text,
                          (uint16_t)length,
                          DOCK_IR_TEST_UART_TIMEOUT_MS);
}

static void DockIrTest_PrintChannel(const char *name,
                                    const DockIrChannelSnapshot *channel)
{
  char buffer[224];
  int length;

  if ((name == NULL) || (channel == NULL))
  {
    return;
  }

  if (channel->frame_valid)
  {
    length = snprintf(
      buffer,
      sizeof(buffer),
      "IR %s act=%u level=%c edge=%lu frame=%lu rpt=%lu err=%lu "
      "addr=0x%02X cmd=0x%02X raw=0x%08lX age=%lums low=%luus high=%luus\r\n",
      name,
      channel->active ? 1U : 0U,
      channel->level_low ? 'L' : 'H',
      (unsigned long)channel->edge_count,
      (unsigned long)channel->valid_frame_count,
      (unsigned long)channel->repeat_frame_count,
      (unsigned long)channel->decode_error_count,
      channel->address,
      channel->command,
      (unsigned long)channel->raw_code,
      (unsigned long)channel->last_frame_age_ms,
      (unsigned long)channel->last_low_us,
      (unsigned long)channel->last_high_us);
  }
  else
  {
    length = snprintf(
      buffer,
      sizeof(buffer),
      "IR %s act=0 level=%c edge=%lu frame=0 rpt=%lu err=%lu "
      "addr=-- cmd=-- raw=-------- age=-- low=%luus high=%luus\r\n",
      name,
      channel->level_low ? 'L' : 'H',
      (unsigned long)channel->edge_count,
      (unsigned long)channel->repeat_frame_count,
      (unsigned long)channel->decode_error_count,
      (unsigned long)channel->last_low_us,
      (unsigned long)channel->last_high_us);
  }

  if (length <= 0)
  {
    return;
  }
  if (length >= (int)sizeof(buffer))
  {
    length = (int)sizeof(buffer) - 1;
  }

  (void)HAL_UART_Transmit(&huart3,
                          (uint8_t *)buffer,
                          (uint16_t)length,
                          DOCK_IR_TEST_UART_TIMEOUT_MS);
}

void App_Run(void *argument)
{
  DockIrSnapshot snapshot;

  (void)argument;

  DockIrTest_Send("\r\n[JINGFANG Dock IR hardware test]\r\n");
  DockIrTest_Send("PF6=LEFT PF7=CENTER PF8=RIGHT, receiver OUT active-low\r\n");
  DockIrTest_Send("USART3 PB10_TX/PB11_RX 921600 8N1, NEC 32-bit decoder\r\n");
  DockIrTest_Send("Receiver side does NOT generate 38kHz; transmitter must send 38kHz bursts\r\n");

  if (!DockIr_Start())
  {
    DockIrTest_Send("[ERR] DockIr_Start failed\r\n");
    for (;;)
    {
      (void)osDelay(1000U);
    }
  }

  DockIrTest_Send("[OK] DockIr started, waiting for IR frames...\r\n");

  for (;;)
  {
    if (DockIr_GetSnapshot(&snapshot))
    {
      char header[80];
      int length = snprintf(header,
                            sizeof(header),
                            "IR SNAP seq=%lu active=0x%02X\r\n",
                            (unsigned long)snapshot.sequence,
                            snapshot.active_mask);
      if (length > 0)
      {
        if (length >= (int)sizeof(header))
        {
          length = (int)sizeof(header) - 1;
        }
        (void)HAL_UART_Transmit(&huart3,
                                (uint8_t *)header,
                                (uint16_t)length,
                                DOCK_IR_TEST_UART_TIMEOUT_MS);
      }

      DockIrTest_PrintChannel("L", &snapshot.channel[DOCK_IR_SENSOR_LEFT]);
      DockIrTest_PrintChannel("C", &snapshot.channel[DOCK_IR_SENSOR_CENTER]);
      DockIrTest_PrintChannel("R", &snapshot.channel[DOCK_IR_SENSOR_RIGHT]);
    }

    (void)osDelay(DOCK_IR_TEST_REPORT_PERIOD_MS);
  }
}
