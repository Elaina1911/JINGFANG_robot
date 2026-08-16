/**
 * @file motor_test.h
 * @brief 独立带 AB 编码器诊断的电机点动测试接口。
 *
 * 本目录只服务于 RZ7889/TB6612 实机电机 bring-up，不属于正式底盘服务。TB6612
 * 目标保留前进、后退、左转、右转开环动作；RZ7889 组合目标先通过 DRV3
 * 升高 32 秒，再使用 5 kHz PWM 和 AB 编码器轮速 PID 直行 7 秒。运行前必须
 * 清空升降机构运动范围、抬高底盘并准备断电手段。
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
  uint32_t segment_ms; /**< RZ7889 直行及其他目标每个动作持续时间，单位 ms。 */
  uint32_t settle_ms; /**< 动作切换前滑行停止时间，单位 ms。 */
} MotorTestConfig;

/**
 * @brief 在独立电机测试固件中执行所选测试动作。
 * @note RZ7889 目标会在 settle_ms 后以 target_rpm_milli 直行 segment_ms，
 *       正常结束后自动 coast；TB6612 目标执行四动作点动序列。
 * @return 测试正常完成并安全 coast 返回 true；任一安全/硬件步骤失败返回 false。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_SEQUENCE_H */
