/**
 * @file incremental_pid.h
 * @brief 使用万分比定点增益的增量式 PID 接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef INCREMENTAL_PID_H
#define INCREMENTAL_PID_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define INCREMENTAL_PID_GAIN_SCALE 10000

typedef struct
{
  /** 比例、积分、微分增益，实际值为字段值 / 10000。 */
  int32_t kp;
  int32_t ki;
  int32_t kd;
  /** 执行器允许的输出闭区间。 */
  int32_t output_min;
  int32_t output_max;
} IncrementalPidConfig;

typedef struct
{
  /** 运行时复制的增益和输出限幅配置。 */
  IncrementalPidConfig config;
  /** e[k-1]。 */
  int32_t previous_error;
  /** e[k-2]。 */
  int32_t previous_previous_error;
  /** 上周期累计输出 u[k-1]，单位与执行器输出一致。 */
  int32_t output;
  /** 初始化完成后才允许调用 Update。 */
  bool initialized;
} IncrementalPid;

/** @brief 校验配置并初始化 PID。 */
bool IncrementalPid_Init(IncrementalPid *pid,
                         const IncrementalPidConfig *config);
/** @brief 清除误差历史并设置限幅后的初始输出。 */
void IncrementalPid_Reset(IncrementalPid *pid, int32_t output);
/** @brief 根据目标和反馈计算一次增量式 PID 输出。 */
bool IncrementalPid_Update(IncrementalPid *pid,
                           int32_t setpoint,
                           int32_t feedback,
                           int32_t *output);

#ifdef __cplusplus
}
#endif

#endif /* INCREMENTAL_PID_H */
