/**
 * @file motor_test.h
 * @brief 独立带轮速反馈诊断的电机测试接口。
 *
 * 当前 MotorTest 主线是 RZ7889：`JINGFANG_motor_test` 使用 5 kHz PWM 和
 * 左右两路 AB 相霍尔反馈执行轮速 PID 闭环，默认跳过 DRV3 并持续直行。
 * TB6612 仅保留为独立兼容/历史硬件测试目标，执行前进、后退、左转、右转
 * 开环动作，不代表当前产品主线。运行 RZ7889 测试前必须抬高底盘并准备断电手段。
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
  uint32_t segment_ms; /**< RZ7889 直行及其他目标每个动作持续时间；0 表示持续运行。 */
  uint32_t settle_ms; /**< 动作切换前滑行停止时间，单位 ms。 */
} MotorTestConfig;

/**
 * @brief 在独立电机测试固件中执行所选测试动作。
 * @note RZ7889 主线目标使用 AB 霍尔轮速 PID；会在 settle_ms 后以
 *       target_rpm_milli 直行，segment_ms 为 0 时持续运行，否则到时后自动
 *       coast。TB6612 兼容目标执行四动作开环点动序列。
 * @return 测试正常完成并安全 coast 返回 true；任一安全/硬件步骤失败返回 false。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_SEQUENCE_H */
