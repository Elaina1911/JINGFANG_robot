/**
 * @file chassis_command.h
 * @brief 上位机下发的底盘速度、加速度、模式和安全标志数据结构。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef CHASSIS_COMMAND_H
#define CHASSIS_COMMAND_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 底盘速度矢量。
 *
 * 线速度单位为 mm/s，角速度单位为 mrad/s。
 */
typedef struct
{
  int32_t linear_mm_per_s; /**< 目标线速度，单位 mm/s。 */
  int32_t angular_mrad_per_s; /**< 目标角速度，单位 mrad/s。 */
  int32_t linear_accel_mm_per_s2; /**< 单条命令允许的线加速度上限，单位 mm/s²。 */
  int32_t angular_accel_mrad_per_s2; /**< 单条命令允许的角加速度上限，单位 mrad/s²。 */
  uint16_t ttl_ms; /**< 命令有效期，单位 ms；0 表示使用系统默认超时。 */
  uint8_t flags; /**< HOLD_YAW/SOFT_STOP/RESET_INTEGRATOR 等动作标志。 */
} ChassisTwist;

#define CHASSIS_COMMAND_FLAG_HOLD_YAW          UINT8_C(0x01)
#define CHASSIS_COMMAND_FLAG_SOFT_STOP         UINT8_C(0x02)
#define CHASSIS_COMMAND_FLAG_RESET_INTEGRATOR  UINT8_C(0x04)

/**
 * @brief 底盘速度命令。
 *
 * 这是控制层与通信层共享的纯数据结构，单位保持一致：
 * - 线速度：mm/s
 * - 角速度：mrad/s
 */
typedef struct
{
  uint32_t sample_time_ms; /**< 生成命令时的本地 tick，单位 ms。 */
  bool enabled; /**< 模式允许执行运动；false 时控制层输出零目标。 */
  ChassisTwist twist; /**< 本次命令的速度、加速度和安全标志。 */
} ChassisCommand;

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_COMMAND_H */
