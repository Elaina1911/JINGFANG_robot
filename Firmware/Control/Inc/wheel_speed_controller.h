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
  int32_t measured_rpm_milli[WHEEL_ID_COUNT];
  WheelSpeedFeedbackSource source[WHEEL_ID_COUNT];
  bool feedback_valid;
} WheelSpeedControllerOutput;

typedef struct
{
  WheelSpeedControllerConfig config;
  IncrementalPid pid[WHEEL_ID_COUNT];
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
