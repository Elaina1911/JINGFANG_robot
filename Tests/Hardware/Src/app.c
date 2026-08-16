/**
 * @file app.c
 * @brief 传感器实机测试固件的统一诊断入口。
 *
 * 该文件通过 HARDWARE_TEST_CASE 编译为多个独立 ELF 目标。每个目标只启动
 * 对应的传感器服务，不启动正式底盘控制、电机输出或上位机协议业务；诊断
 * 文本统一从 USART3 PB10/PB11 以 921600 发送，便于串口助手直接观察。
 */
#include "app.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "app_config.h"
#include "cmsis_os2.h"
#include "encoder.h"
#include "hardware_test_config.h"
#include "hiwonder_imu.h"
#include "imu.h"
#include "magnetic_encoder.h"
#include "main.h"
#include "obstacle.h"
#include "platform.h"
#include "robot_state.h"
#if defined(HARDWARE_TEST_CASE) && (HARDWARE_TEST_CASE == 5)
#include "uart_stress_test.h"
#endif
#if defined(HARDWARE_TEST_CASE) && (HARDWARE_TEST_CASE == 6)
#include "uart_text_test.h"
#endif
#include "usart.h"

#define HARDWARE_TEST_CASE_ENCODER 1
#define HARDWARE_TEST_CASE_MT6701  2
#define HARDWARE_TEST_CASE_IMU     3
#define HARDWARE_TEST_CASE_TOF     4
#define HARDWARE_TEST_CASE_UART_STRESS 5
#define HARDWARE_TEST_CASE_UART_TEXT   6

#ifndef HARDWARE_TEST_CASE
#error "HARDWARE_TEST_CASE must be supplied by the target CMake definition"
#endif

/** @brief 将诊断文本以有限超时发送到 USART3，避免日志阻塞任务。 */
static void HardwareTest_Log(const char *format, ...)
{
  char buffer[256];
  va_list arguments;
  int length;

  va_start(arguments, format);
  length = vsnprintf(buffer, sizeof(buffer), format, arguments);
  va_end(arguments);
  if (length <= 0)
  {
    return;
  }
  if (length >= (int)sizeof(buffer))
  {
    length = (int)sizeof(buffer) - 1;
  }
  (void)HAL_UART_Transmit(&huart3, (uint8_t *)buffer,
                          (uint16_t)length, 20U);
}

/** @brief 记录初始化失败并停在安全诊断循环，不输出任何电机 PWM。 */
static void HardwareTest_ReportStartFailure(const char *name)
{
  HardwareTest_Log("[ERR] %s start failed, check wiring/power\r\n", name);
}

/**
 * @brief 将浮点角度拆成符号、整数角度和百分之一度，避免依赖 printf 浮点格式化。
 * @param degrees 输入角度。
 * @param sign 输出符号字符，始终为 '+' 或 '-'。
 * @param whole 输出绝对值的整数部分。
 * @param fraction 输出绝对值的小数部分，单位为百分之一度。
 */
#if HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_IMU
static void HardwareTest_SplitAngle(float degrees, char *sign,
                                    int32_t *whole, uint32_t *fraction)
{
  float magnitude = degrees;
  uint32_t centidegrees;

  if (magnitude < 0.0f)
  {
    *sign = '-';
    magnitude = -magnitude;
  }
  else
  {
    *sign = '+';
  }

  centidegrees = (uint32_t)(magnitude * 100.0f + 0.5f);
  *whole = (int32_t)(centidegrees / 100U);
  *fraction = centidegrees % 100U;
}
#endif

/** @brief 输出 AB 霍尔两路累计计数、边沿计数和 milli-rpm。 */
#if HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_ENCODER
static void HardwareTest_RunEncoder(void)
{
  static const EncoderConfig config = {
    .counts_per_revolution = HARDWARE_TEST_ENCODER_COUNTS_PER_REVOLUTION,
    .stop_timeout_ms = HARDWARE_TEST_ENCODER_STOP_TIMEOUT_MS,
    .window_min_counts = HARDWARE_TEST_ENCODER_WINDOW_MIN_COUNTS,
    .left_direction_inverted = APP_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = APP_ENCODER_RIGHT_DIRECTION_INVERTED
  };
  EncoderSnapshot snapshot;
  uint32_t next_log_ms = 0U;

  if (!Encoder_Start(&config))
  {
    HardwareTest_ReportStartFailure("AB encoder");
  }
  else
  {
    HardwareTest_Log("[OK] AB encoder started, %u wheel counts/rev\r\n",
                     (unsigned)HARDWARE_TEST_ENCODER_COUNTS_PER_REVOLUTION);
  }

  for (;;)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    Encoder_Update(now_ms);
    if ((int32_t)(now_ms - next_log_ms) >= 0)
    {
      if (Encoder_GetSnapshot(&snapshot))
      {
        HardwareTest_Log(
          "AB t=%lu seq=%lu L(c=%ld rpm=%ld e=%lu) "
          "R(c=%ld rpm=%ld e=%lu)\r\n",
          (unsigned long)now_ms, (unsigned long)snapshot.sequence,
          (long)snapshot.count[0], (long)snapshot.rpm_milli[0],
          (unsigned long)snapshot.edge_count[0],
          (long)snapshot.count[1], (long)snapshot.rpm_milli[1],
          (unsigned long)snapshot.edge_count[1]);
      }
      next_log_ms = now_ms + HARDWARE_TEST_LOG_PERIOD_MS;
    }
    (void)osDelay(Platform_MillisecondsToKernelTicks(
      HARDWARE_TEST_POLL_PERIOD_MS));
  }
}
#endif

/** @brief 输出两颗 MT6701 的角度、CRC 状态、连续位置和转速。 */
#if HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_MT6701
static void HardwareTest_RunMt6701(void)
{
  static const MagneticEncoderConfig config = {
    .left_direction_inverted = APP_ENCODER_LEFT_DIRECTION_INVERTED,
    .right_direction_inverted = APP_ENCODER_RIGHT_DIRECTION_INVERTED
  };
  MagneticEncoderSnapshot snapshot;
  uint32_t next_log_ms = 0U;

  if (!MagneticEncoder_Start(&config))
  {
    HardwareTest_ReportStartFailure("MT6701");
  }
  else
  {
    HardwareTest_Log("[OK] MT6701 SPI1(left)+SPI2(right) started\r\n");
  }

  for (;;)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    MagneticEncoder_Update(now_ms);
    if ((int32_t)(now_ms - next_log_ms) >= 0)
    {
      if (MagneticEncoder_GetSnapshot(&snapshot))
      {
        HardwareTest_Log(
          "MT t=%lu seq=%lu mask=0x%08lx "
          "L(raw=%u crc=%u pos=%ld rpm=%ld) "
          "R(raw=%u crc=%u pos=%ld rpm=%ld)\r\n",
          (unsigned long)now_ms, (unsigned long)snapshot.sequence,
          (unsigned long)snapshot.valid_mask,
          snapshot.wheel[0].sample.raw_angle,
          snapshot.wheel[0].sample.crc_ok ? 1U : 0U,
          (long)snapshot.wheel[0].position_count,
          (long)snapshot.wheel[0].rpm_milli,
          snapshot.wheel[1].sample.raw_angle,
          snapshot.wheel[1].sample.crc_ok ? 1U : 0U,
          (long)snapshot.wheel[1].position_count,
          (long)snapshot.wheel[1].rpm_milli);
      }
      next_log_ms = now_ms + HARDWARE_TEST_LOG_PERIOD_MS;
    }
    (void)osDelay(Platform_MillisecondsToKernelTicks(
      HARDWARE_TEST_POLL_PERIOD_MS));
  }
}
#endif

/** @brief 输出 IMU 最新姿态、四元数有效位和故障统计。 */
#if HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_IMU
static void HardwareTest_RunImu(void)
{
  static const ImuConfig config = {
    .target_baudrate = HARDWARE_TEST_IMU_TARGET_BAUDRATE,
    .boot_probe_ms = HARDWARE_TEST_IMU_BOOT_PROBE_MS,
    .retry_delay_ms = HARDWARE_TEST_IMU_RETRY_DELAY_MS,
    .sample_timeout_ms = HARDWARE_TEST_IMU_SAMPLE_TIMEOUT_MS,
    .command_timeout_ms = HARDWARE_TEST_IMU_COMMAND_TIMEOUT_MS,
    .report_flags = HARDWARE_TEST_IMU_REPORT_FLAGS,
    .return_rate_code = HARDWARE_TEST_IMU_RETURN_RATE_CODE
  };
  ImuSnapshot snapshot;
  ImuStats stats;
  char roll_sign;
  char pitch_sign;
  char yaw_sign;
  int32_t roll_whole;
  int32_t pitch_whole;
  int32_t yaw_whole;
  uint32_t roll_fraction;
  uint32_t pitch_fraction;
  uint32_t yaw_fraction;
  uint32_t next_log_ms = 0U;

  if (!Imu_Start(&config))
  {
    HardwareTest_ReportStartFailure("USART2 IMU");
  }
  else
  {
    HardwareTest_Log("[OK] IMU USART2 fixed 921600/250Hz runtime config\r\n");
  }

  for (;;)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    if ((int32_t)(now_ms - next_log_ms) >= 0)
    {
      if (Imu_GetSnapshot(&snapshot))
      {
        stats = Imu_GetStats();
        HardwareTest_SplitAngle(snapshot.roll_deg, &roll_sign, &roll_whole,
                                &roll_fraction);
        HardwareTest_SplitAngle(snapshot.pitch_deg, &pitch_sign,
                                &pitch_whole, &pitch_fraction);
        HardwareTest_SplitAngle(snapshot.yaw_deg, &yaw_sign, &yaw_whole,
                                &yaw_fraction);
        HardwareTest_Log(
          "IMU t=%lu seq=%lu mask=0x%08lx "
          "rpy=%c%ld.%02lu,%c%ld.%02lu,%c%ld.%02lu "
          "parse(ok=%lu crc=%lu len=%lu drop=%lu) "
          "err(uart=%lu dma=%lu prov=%lu/%lu)\r\n",
          (unsigned long)now_ms, (unsigned long)snapshot.sequence,
          (unsigned long)snapshot.frame_mask,
          roll_sign, (long)roll_whole, (unsigned long)roll_fraction,
          pitch_sign, (long)pitch_whole, (unsigned long)pitch_fraction,
          yaw_sign, (long)yaw_whole, (unsigned long)yaw_fraction,
          (unsigned long)stats.parser.valid_frames,
          (unsigned long)stats.parser.checksum_errors,
          (unsigned long)stats.parser.length_errors,
          (unsigned long)stats.parser.discarded_bytes,
          (unsigned long)stats.uart_error_events,
          (unsigned long)stats.dma_overrun_bytes,
          (unsigned long)stats.runtime_config_attempts,
          (unsigned long)stats.runtime_config_failures);
      }
      next_log_ms = now_ms + HARDWARE_TEST_LOG_PERIOD_MS;
    }
    (void)osDelay(Platform_MillisecondsToKernelTicks(
      HARDWARE_TEST_POLL_PERIOD_MS));
  }
}
#endif

/** @brief 输出从左侧到右侧五路 ToF 距离、有效位和安全禁止位。 */
#if HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_TOF
static void HardwareTest_RunTof(void)
{
  static const ObstacleConfig config = {
    .poll_period_ms = HARDWARE_TEST_POLL_PERIOD_MS,
    .sample_timeout_ms = HARDWARE_TEST_TOF_SAMPLE_TIMEOUT_MS,
    .recovery_initial_delay_ms = HARDWARE_TEST_TOF_RECOVERY_INITIAL_DELAY_MS,
    .recovery_max_delay_ms = HARDWARE_TEST_TOF_RECOVERY_MAX_DELAY_MS,
    .stop_distance_mm = {
      [TOF_BOARD_SENSOR_LEFT_SIDE] = HARDWARE_TEST_TOF_SIDE_STOP_MM,
      [TOF_BOARD_SENSOR_LEFT_FRONT] = HARDWARE_TEST_TOF_FRONT_STOP_MM,
      [TOF_BOARD_SENSOR_FRONT_CENTER] = HARDWARE_TEST_TOF_FRONT_STOP_MM,
      [TOF_BOARD_SENSOR_RIGHT_FRONT] = HARDWARE_TEST_TOF_FRONT_STOP_MM,
      [TOF_BOARD_SENSOR_RIGHT_SIDE] = HARDWARE_TEST_TOF_SIDE_STOP_MM},
    .release_distance_mm = {
      [TOF_BOARD_SENSOR_LEFT_SIDE] = HARDWARE_TEST_TOF_SIDE_RELEASE_MM,
      [TOF_BOARD_SENSOR_LEFT_FRONT] = HARDWARE_TEST_TOF_FRONT_RELEASE_MM,
      [TOF_BOARD_SENSOR_FRONT_CENTER] = HARDWARE_TEST_TOF_FRONT_RELEASE_MM,
      [TOF_BOARD_SENSOR_RIGHT_FRONT] = HARDWARE_TEST_TOF_FRONT_RELEASE_MM,
      [TOF_BOARD_SENSOR_RIGHT_SIDE] = HARDWARE_TEST_TOF_SIDE_RELEASE_MM}
  };
  ObstacleSnapshot snapshot;
  uint32_t next_log_ms = 0U;

  if (!Obstacle_Start(&config))
  {
    HardwareTest_ReportStartFailure("five ToF");
  }
  else
  {
    HardwareTest_Log("[OK] ToF LS=L0(I2C5) LF=L0(I2C2) "
                     "FC=L1(I2C4) RF=L0(I2C1) RS=L0(I2C3)\r\n");
  }

  for (;;)
  {
    uint32_t now_ms = Platform_TimeMilliseconds();

    if ((int32_t)(now_ms - next_log_ms) >= 0)
    {
      if (Obstacle_GetSnapshot(&snapshot))
      {
        HardwareTest_Log(
          "ToF t=%lu seq=%lu init=0x%02lx valid=0x%02lx "
          "blocked=0x%02lx unavailable=0x%02lx "
          "LS=%u LF=%u FC=%u RF=%u RS=%u "
          "status=%u/%u/%u/%u/%u\r\n",
          (unsigned long)now_ms, (unsigned long)snapshot.sequence,
          (unsigned long)snapshot.initialized_mask,
          (unsigned long)snapshot.valid_mask,
          (unsigned long)snapshot.blocked_mask,
          (unsigned long)snapshot.unavailable_mask,
          (unsigned int)snapshot.distance_mm[TOF_BOARD_SENSOR_LEFT_SIDE],
          (unsigned int)snapshot.distance_mm[TOF_BOARD_SENSOR_LEFT_FRONT],
          (unsigned int)snapshot.distance_mm[TOF_BOARD_SENSOR_FRONT_CENTER],
          (unsigned int)snapshot.distance_mm[TOF_BOARD_SENSOR_RIGHT_FRONT],
          (unsigned int)snapshot.distance_mm[TOF_BOARD_SENSOR_RIGHT_SIDE],
          (unsigned int)snapshot.status[TOF_BOARD_SENSOR_LEFT_SIDE],
          (unsigned int)snapshot.status[TOF_BOARD_SENSOR_LEFT_FRONT],
          (unsigned int)snapshot.status[TOF_BOARD_SENSOR_FRONT_CENTER],
          (unsigned int)snapshot.status[TOF_BOARD_SENSOR_RIGHT_FRONT],
          (unsigned int)snapshot.status[TOF_BOARD_SENSOR_RIGHT_SIDE]);
      }
      next_log_ms = now_ms + HARDWARE_TEST_LOG_PERIOD_MS;
    }
    (void)osDelay(Platform_MillisecondsToKernelTicks(
      HARDWARE_TEST_POLL_PERIOD_MS));
  }
}
#endif

/** @brief 初始化共享安全状态并进入编译期选择的传感器实机测试。 */
void App_Run(void *argument)
{
  (void)argument;
  Platform_Init();
  if (!RobotState_Init(APP_COMMAND_TIMEOUT_MS))
  {
    HardwareTest_ReportStartFailure("RobotState");
    Platform_Panic();
  }

#if HARDWARE_TEST_CASE != HARDWARE_TEST_CASE_UART_STRESS
  HardwareTest_Log("\r\n[JINGFANG hardware test] case=%d\r\n",
                   HARDWARE_TEST_CASE);
#endif

#if HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_ENCODER
  HardwareTest_RunEncoder();
#elif HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_MT6701
  HardwareTest_RunMt6701();
#elif HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_IMU
  HardwareTest_RunImu();
#elif HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_TOF
  HardwareTest_RunTof();
#elif HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_UART_STRESS
  HardwareTest_RunUartStress();
#elif HARDWARE_TEST_CASE == HARDWARE_TEST_CASE_UART_TEXT
  HardwareTest_RunUartText();
#else
#error "Unsupported HARDWARE_TEST_CASE"
#endif
}
