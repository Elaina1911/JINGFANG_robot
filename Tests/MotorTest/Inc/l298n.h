/**
 * @file l298n.h
 * @brief 独立电机实机测试使用的 L298N 双输入驱动抽象。
 *
 * 本文件只属于 Tests/MotorTest，不进入正式电机驱动层。
 * ENA/ENB 使用模块跳帽固定为高，IN1/IN2 或 IN3/IN4 使用两路
 * 互斥 PWM 完成调速和换向。因此测试固件不能实现真正的 coast，
 * “coast”请求会退化为两个方向输入同时拉低的快速停止。
 */
#ifndef MOTOR_TEST_L298N_H
#define MOTOR_TEST_L298N_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief L298N 逻辑占空比上限，10000 表示 100%。 */
#define L298N_DUTY_MAX 10000U

/** @brief 零速时的桥臂状态。 */
typedef enum
{
  L298N_STOP_COAST = 0,
  L298N_STOP_BRAKE
} L298nStopMode;

/** @brief 一路电机的两个方向输入占空比。 */
typedef struct
{
  uint16_t input_a_duty;
  uint16_t input_b_duty;
  bool enabled;
} L298nInputDuty;

/**
 * @brief 底层写入 IN-A/IN-B 两路 PWM 的回调。
 * @param enabled 逻辑驱动请求；跳帽版板级适配在 false 时强制双输入为零。
 */
typedef bool (*L298nWriteInputs)(void *context,
                                uint16_t input_a_duty,
                                uint16_t input_b_duty,
                                bool enabled);

/** @brief 一路 L298N 电机通道实例。 */
typedef struct
{
  L298nWriteInputs write_inputs;
  void *context;
  bool direction_inverted;
} L298n;

/** @brief 将带符号占空比转换为互斥的两路 L298N 输入。 */
bool L298n_ComputeInputs(int16_t signed_duty,
                        bool direction_inverted,
                        L298nStopMode zero_mode,
                        L298nInputDuty *inputs);

/** @brief 绑定底层回调并以 coast 状态初始化一路通道。 */
bool L298n_Init(L298n *device,
                L298nWriteInputs write_inputs,
                void *context,
                bool direction_inverted);

/** @brief 设置 -10000..10000 的带符号输出。 */
bool L298n_SetDuty(L298n *device, int16_t signed_duty);

/** @brief 设置滑行或刹车停止状态。 */
bool L298n_Stop(L298n *device, L298nStopMode mode);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_L298N_H */
