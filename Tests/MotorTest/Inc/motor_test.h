/**
 * @file motor_test.h
 * @brief 独立带 AB 编码器诊断的电机点动测试接口。
 *
 * 本目录只服务于 RZ7889/TB6612 实机电机 bring-up，不属于正式底盘服务。测试顺序固定为
 * 前进、后退、左转、右转，运行前必须抬高底盘并准备硬件断电手段。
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
  uint16_t duty; /**< 归一化占空比，范围 1..1500。 */
  uint32_t segment_ms; /**< 每个动作持续时间，单位 ms。 */
  uint32_t settle_ms; /**< 动作切换前滑行停止时间，单位 ms。 */
} MotorTestConfig;

/**
 * @brief 在独立测试固件中执行一次四动作底盘点动序列。
 * @return 完成并安全 coast 返回 true；任一安全/硬件步骤失败返回 false。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_SEQUENCE_H */
