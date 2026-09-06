/**
 * @file motor_test.h
 * @brief 独立电机测试接口。
 *
 * 当前主线目标 `JINGFANG_motor_test` 使用 RZ7889 + 左右 AB 相霍尔 + 轮速 PID。
 * 它是“诊断固件”，不是正式运行控制：默认持续运行并从 USART3 周期输出
 * STATE / ENC / CTRL / PWM。
 *
 * 运行期发现霍尔方向反、反馈超速、疑似堵转、反馈不可用或 MotorOutput 拒绝
 * 时，MotorTest 只记录 WARN 并继续诊断，不因为这些现场问题自动结束测试。
 * 测试人员应抬高底盘，确保轮子悬空，并随时具备人工复位/断电条件。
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
  /** 开环占空比或闭环 PID 输出绝对上限；10000 表示 100%。 */
  uint16_t duty;
  /** RZ7889 闭环目标速度，单位 milli-rpm；40000 表示 40 rpm。 */
  int32_t target_rpm_milli;
  /** RZ7889 运行时长；0 表示持续运行，非 0 表示到时后正常 coast。 */
  uint32_t segment_ms;
  /** 动作前 coast 等待时间，单位 ms。 */
  uint32_t settle_ms;
} MotorTestConfig;

/**
 * @brief 执行所选 MotorTest。
 *
 * RZ7889 主线：
 * - 反馈正常时使用 PID；
 * - 反馈暂时不能用于 PID 时使用受限 fallback duty，并继续打印诊断；
 * - 方向/超速/堵转等只报警，不自动结束；
 * - segment_ms=0 时持续运行到人工复位/断电。
 *
 * @return true 表示有限时长测试正常结束；false 仅表示配置非法或测试任务本身已
 *         无法可靠继续（例如 RTOS delay 失败），不是普通霍尔/方向诊断告警。
 */
bool MotorTest_RunBlocking(const MotorTestConfig *config);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_SEQUENCE_H */
