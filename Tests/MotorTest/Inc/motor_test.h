/**
 * @file motor_test.h
 * @brief 独立带 AB 编码器诊断的电机点动测试接口。
 *
 * 本目录只服务于 RZ7889/TB6612 实机电机 bring-up，不属于正式底盘服务。通用
 * PWM 目标按前进、后退、左转、右转执行；RZ7889 目标使用已验证的 5 kHz
 * PWM，并应用实测得到的 DRV1 方向反相。运行前必须抬高底盘并准备断电手段。
 */
#ifndef MOTOR_TEST_SEQUENCE_H
#define MOTOR_TEST_SEQUENCE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint16_t duty; /**< 开环占空比或闭环 PID 输出绝对上限，10000 表示 100%。 */
  int32_t target_rpm_milli; /**< 闭环目标转速绝对值，单位 milli-rpm。 */
  uint32_t segment_ms; /**< 每个动作持续时间，单位 ms。 */
  uint32_t settle_ms; /**< 动作切换前滑行停止时间，单位 ms。 */
} MotorTestConfig;

/**
 * @brief 在独立 PWM 测试固件中执行一次四动作底盘点动序列。
 * @return 完成并安全 coast 返回 true；任一安全/硬件步骤失败返回 false。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_SEQUENCE_H */
