/**
 * @file motor_diagnostic.h
 * @brief 底盘控制周期到通信任务之间的电机诊断快照接口。
 *
 * 控制任务是唯一写者，通信任务是读者。模块只发布控制目标、反馈和软件下发结果，
 * 不参与控制决策，也不把驱动函数返回成功解释为物理 PWM 或电机一定已经转动。
 */
#ifndef MOTOR_DIAGNOSTIC_H
#define MOTOR_DIAGNOSTIC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_DIAGNOSTIC_STATUS_COMMAND_READ       UINT16_C(0x0001)
#define MOTOR_DIAGNOSTIC_STATUS_FEEDBACK_READ      UINT16_C(0x0002)
#define MOTOR_DIAGNOSTIC_STATUS_FEEDBACK_BOTH_VALID UINT16_C(0x0004)
#define MOTOR_DIAGNOSTIC_STATUS_CONTROLLER_OK      UINT16_C(0x0008)
#define MOTOR_DIAGNOSTIC_STATUS_OUTPUT_ACCEPTED    UINT16_C(0x0010)
#define MOTOR_DIAGNOSTIC_STATUS_MOTION_ALLOWED     UINT16_C(0x0020)
#define MOTOR_DIAGNOSTIC_STATUS_COAST_REQUESTED    UINT16_C(0x0040)

/** @brief 单个控制周期形成的电机诊断数据。 */
typedef struct
{
  uint32_t sample_time_ms;       /**< 控制周期本地时间戳。 */
  int32_t target_mrpm[2];        /**< 左右轮闭环目标，单位 milli-rpm。 */
  int32_t measured_mrpm[2];      /**< 左右轮反馈，单位 milli-rpm。 */
  int16_t controller_duty[2];    /**< PID 请求占空比，范围 -10000..10000。 */
  int16_t accepted_duty[2];      /**< MotorOutput 接受的占空比；拒绝或 coast 为 0。 */
  uint16_t status_flags;         /**< MOTOR_DIAGNOSTIC_STATUS_* 位图。 */
} MotorDiagnosticSnapshot;

/** @brief 清零诊断状态；应用初始化时调用一次。 */
void MotorDiagnostic_Reset(void);

/** @brief 由唯一控制任务发布一个完整周期的诊断快照。 */
void MotorDiagnostic_Publish(const MotorDiagnosticSnapshot *snapshot);

/** @brief 原子读取最新快照；尚未发布或连续读到写入竞争时返回 false。 */
bool MotorDiagnostic_GetSnapshot(MotorDiagnosticSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_DIAGNOSTIC_H */
