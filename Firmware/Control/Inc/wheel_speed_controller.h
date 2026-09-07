/**
 * @file wheel_speed_controller.h
 * @brief 左右轮 milli-rpm 到有符号 PWM 的双 PID 控制接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef WHEEL_SPEED_CONTROLLER_H
#define WHEEL_SPEED_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "incremental_pid.h"
#include "wheel_feedback.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  /** 两路增量 PID 配置。 */
  IncrementalPidConfig pid[WHEEL_ID_COUNT];
  /** 反馈快照最大允许年龄，单位 ms。 */
  uint32_t feedback_timeout_ms;
  /** 起步和换向时注入的正占空比幅值；0 表示禁用前馈。 */
  int32_t start_duty;
} WheelSpeedControllerConfig;

typedef struct
{
  /** 左右轮目标速度，单位 milli-rpm。 */
  int32_t rpm_milli[WHEEL_ID_COUNT];
} WheelSpeedSetpoint;

typedef struct
{
  /** 左右轮带符号占空比。 */
  int16_t duty[WHEEL_ID_COUNT];
  /** 本周期实际测得的左右轮速度，单位 milli-rpm。 */
  int32_t measured_rpm_milli[WHEEL_ID_COUNT];
  /** 每一路反馈的物理来源，便于遥测诊断霍尔/磁编码器选择。 */
  WheelSpeedFeedbackSource source[WHEEL_ID_COUNT];
  /** 两路反馈都通过有效位和新鲜度检查。 */
  bool feedback_valid;
} WheelSpeedControllerOutput;

typedef struct
{
  /** 启动时复制的双轮 PID 配置和反馈超时。 */
  WheelSpeedControllerConfig config;
  /** 左右轮独立的增量式 PID 运行状态。 */
  IncrementalPid pid[WHEEL_ID_COUNT];
  /** 上周期左右轮目标方向：-1 反转、0 停止、1 正转。 */
  int8_t target_direction[WHEEL_ID_COUNT];
  /** 初始化成功后才允许执行 Update。 */
  bool initialized;
} WheelSpeedController;

/** @brief 校验并初始化两路 PID。 */
bool WheelSpeedController_Init(WheelSpeedController *controller,
                               const WheelSpeedControllerConfig *config);
/** @brief 复位两路 PID 输出和误差历史。 */
void WheelSpeedController_Reset(WheelSpeedController *controller);
/** @brief 在反馈新鲜且双轮有效时计算两路 PWM。 */
bool WheelSpeedController_Update(WheelSpeedController *controller,
                                 const WheelSpeedSetpoint *setpoint,
                                 const WheelSpeedFeedbackSnapshot *feedback,
                                 uint32_t now_ms,
                                 WheelSpeedControllerOutput *output);

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_SPEED_CONTROLLER_H */
