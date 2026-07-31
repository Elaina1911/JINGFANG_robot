/**
 * @file imu.h
 * @brief USART2 Hiwonder IMU 服务配置、快照和统计接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef IMU_H
#define IMU_H

#include <stdbool.h>
#include <stdint.h>

#include "hiwonder_imu.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 目标运行波特率，当前为 921600。 */
  uint32_t target_baudrate;
  /** provisioning 临时波特率，当前为 115200。 */
  uint32_t fallback_baudrate;
  uint32_t boot_probe_ms;
  uint32_t retry_delay_ms;
  uint32_t sample_timeout_ms;
  uint32_t command_timeout_ms;
  /** REPORTSET/RETURNRATE 使用的配置字段。 */
  uint8_t report_flags;
  uint8_t return_rate_code;
  /** provisioning 后是否发送 SAVE。 */
  bool save_after_provision;
} ImuConfig;

typedef HiwonderImuSnapshot ImuSnapshot;

typedef struct
{
  HiwonderImuParserStats parser;
  uint32_t uart_error_events;
  uint32_t dma_overrun_bytes;
  uint32_t provisioning_attempts;
  uint32_t provisioning_failures;
} ImuStats;

/** @brief 创建 IMU 任务并启动 DMA/探测/provisioning 状态机。 */
bool Imu_Start(const ImuConfig *config);
/** @brief 非阻塞读取最近一次物理量快照。 */
bool Imu_GetSnapshot(ImuSnapshot *snapshot);
/** @brief 读取 IMU parser、UART、DMA 和 provisioning 统计。 */
ImuStats Imu_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
