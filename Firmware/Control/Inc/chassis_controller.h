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
  /** 单轮目标速度绝对值上限，单位 milli-rpm。 */
  int32_t max_wheel_rpm_milli;
  /** 线速度最大变化率，单位 mm/s²。 */
  uint32_t max_linear_accel_mm_per_s2;
  /** 角速度最大变化率，单位 mrad/s²。 */
  uint32_t max_angular_accel_mrad_per_s2;
  /** 是否允许在命令显式设置 HOLD_YAW 时使用 IMU 锁定航向。 */
  bool heading_hold_enabled;
  /** IMU 航向反馈允许的最大年龄，单位 ms；超时立即退出保持。 */
  uint32_t heading_feedback_timeout_ms;
  /** 进入航向保持所需的线速度绝对值，单位 mm/s。 */
  int32_t heading_hold_linear_threshold_mm_per_s;
  /** 允许驾驶员微调的角速度死区，单位 mrad/s。 */
  int32_t heading_hold_angular_deadband_mrad_per_s;
  /** 航向误差到角速度修正量的增量式 PID 配置。 */
  IncrementalPidConfig heading_pid;
} ChassisControllerConfig;

typedef struct
{
  /** 采样本地时间，单位 ms。 */
  uint32_t sample_time_ms;
  /** 当前 yaw 是否来自完整且未超时的 IMU 姿态帧。 */
  bool valid;
  /** IMU 航向角，单位毫度（mdeg）；正方向由 IMU 坐标约定决定。 */
  int32_t yaw_mdeg;
} ChassisHeadingFeedback;

typedef struct
{
  /** 本周期输入命令副本。 */
  ChassisCommand command;
  /** 经过航向修正、幅值限幅和加速度限制后的底盘目标。 */
  ChassisTwist limited_twist;
  /** 航向 PID 叠加到角速度上的修正量，单位 mrad/s。 */
  int32_t heading_correction_mrad_per_s;
  /** 本周期是否实际启用了 HOLD_YAW。 */
  bool heading_hold_active;
  /** 差速运动学换算出的左右轮目标速度。 */
  WheelSpeedSetpoint wheel_setpoint;
  /** 左右轮 PID 计算结果及其反馈诊断。 */
  WheelSpeedControllerOutput wheel_output;
  /** 命令 TTL、使能和模式检查是否通过。 */
  bool command_valid;
  /** 两路轮速反馈均有效且未超时。 */
  bool feedback_valid;
} ChassisControllerOutput;

typedef struct
{
  /** 启动时复制的机械、限幅和 PID 配置。 */
  ChassisControllerConfig config;
  /** 左右轮速度闭环控制器。 */
  WheelSpeedController wheel_controller;
  /** 航向保持使用的增量式 PID 状态。 */
  IncrementalPid heading_pid;
  /** 上一次经过斜率限制的底盘目标，用于计算下一步最大变化量。 */
  ChassisTwist last_limited_twist;
  /** 上一次斜率限制更新时间，单位 ms。 */
  uint32_t last_limited_twist_ms;
  /** last_limited_twist 是否已经建立，首次更新从零速开始。 */
  bool limited_twist_valid;
  /** 航向保持锁存的目标 yaw，单位 mdeg。 */
  int32_t heading_target_yaw_mdeg;
  /** heading_target_yaw_mdeg 是否有效。 */
  bool heading_target_valid;
  /** 控制器当前是否处于航向保持内部状态。 */
  bool heading_hold_active;
  /** 所有子控制器初始化成功后置 true。 */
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
