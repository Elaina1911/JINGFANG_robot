/**
 * @file chassis_controller.h
 * @brief 差速底盘命令整形、航向保持和轮速闭环控制接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef CHASSIS_CONTROLLER_H
#define CHASSIS_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "chassis_command.h"
#include "chassis_kinematics.h"
#include "incremental_pid.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 轮周长/轮距配置。 */
  ChassisKinematicsConfig kinematics;
  /** 左右轮 PID 和反馈超时。 */
  WheelSpeedControllerConfig wheel_controller;
  /** 命令全局 TTL，单位 ms。 */
  uint32_t command_timeout_ms;
  /** 线速度上限，单位 mm/s。 */
  int32_t max_linear_mm_per_s;
  /** 角速度上限，单位 mrad/s。 */
  int32_t max_angular_mrad_per_s;
  /** 线/角加速度上限，单位 mm/s^2、mrad/s^2。 */
  uint32_t max_linear_accel_mm_per_s2;
  uint32_t max_angular_accel_mrad_per_s2;
  bool heading_hold_enabled;
  uint32_t heading_feedback_timeout_ms;
  int32_t heading_hold_linear_threshold_mm_per_s;
  int32_t heading_hold_angular_deadband_mrad_per_s;
  IncrementalPidConfig heading_pid;
} ChassisControllerConfig;

typedef struct
{
  /** 采样本地时间，单位 ms。 */
  uint32_t sample_time_ms;
  bool valid;
  int32_t yaw_mdeg;
  int32_t yaw_rate_mdps;
} ChassisHeadingFeedback;

typedef struct
{
  /** 本周期输入命令副本。 */
  ChassisCommand command;
  ChassisTwist limited_twist;
  int32_t heading_correction_mrad_per_s;
  bool heading_hold_active;
  WheelSpeedSetpoint wheel_setpoint;
  WheelSpeedControllerOutput wheel_output;
  bool command_valid;
  bool feedback_valid;
} ChassisControllerOutput;

typedef struct
{
  ChassisControllerConfig config;
  WheelSpeedController wheel_controller;
  IncrementalPid heading_pid;
  ChassisTwist last_limited_twist;
  uint32_t last_limited_twist_ms;
  bool limited_twist_valid;
  int32_t heading_target_yaw_mdeg;
  bool heading_target_valid;
  bool heading_hold_active;
  bool initialized;
} ChassisController;

/** @brief 校验配置并初始化子控制器。 */
bool ChassisController_Init(ChassisController *controller,
                            const ChassisControllerConfig *config);
/** @brief 清除 PID、斜率和航向锁存历史。 */
void ChassisController_Reset(ChassisController *controller);
/** @brief 执行一次命令到左右轮占空比的控制计算。 */
bool ChassisController_Update(ChassisController *controller,
                              const ChassisCommand *command,
                              const WheelSpeedFeedbackSnapshot *feedback,
                              const ChassisHeadingFeedback *heading_feedback,
                              uint32_t now_ms,
                              ChassisControllerOutput *output);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_CONTROLLER_H */
