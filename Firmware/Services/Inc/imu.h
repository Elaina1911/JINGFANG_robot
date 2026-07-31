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
  uint32_t target_baudrate;
  uint32_t fallback_baudrate;
  uint32_t boot_probe_ms;
  uint32_t retry_delay_ms;
  uint32_t sample_timeout_ms;
  uint32_t command_timeout_ms;
  uint8_t report_flags;
  uint8_t return_rate_code;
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

bool Imu_Start(const ImuConfig *config);
bool Imu_GetSnapshot(ImuSnapshot *snapshot);
ImuStats Imu_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* IMU_H */
