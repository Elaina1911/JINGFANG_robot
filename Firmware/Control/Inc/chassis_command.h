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
  int32_t linear_mm_per_s;
  int32_t angular_mrad_per_s;
} ChassisTwist;

/**
 * @brief 底盘速度命令。
 *
 * 这是控制层与通信层共享的纯数据结构，单位保持一致：
 * - 线速度：mm/s
 * - 角速度：mrad/s
 */
typedef struct
{
  uint32_t sample_time_ms;
  bool enabled;
  ChassisTwist twist;
} ChassisCommand;

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_COMMAND_H */
