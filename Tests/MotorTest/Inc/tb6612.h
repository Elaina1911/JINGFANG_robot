/**
 * @file tb6612.h
 * @brief 独立电机实机测试使用的 TB6612 双 H 桥抽象。
 *
 * 本文件只属于 Tests/MotorTest，不进入正式底盘电机驱动层。TB6612 使用
 * AIN1/AIN2 或 BIN1/BIN2 选择方向，PWMA/PWMB 输入 PWM 调速；STBY 在本
 * 测试接线中由外部上拉到 5 V，软件不占用额外 MCU 引脚。
 */
#ifndef MOTOR_TEST_TB6612_H
#define MOTOR_TEST_TB6612_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief TB6612 逻辑占空比上限，10000 表示 100%。 */
#define TB6612_DUTY_MAX 10000U

/** @brief TB6612 的停止方式；滑行通过 PWM=0，刹车通过 IN1=IN2=1。 */
typedef enum
{
  TB6612_STOP_COAST = 0,
  TB6612_STOP_BRAKE
} Tb6612StopMode;

/** @brief 一路 TB6612 通道的方向电平和 PWMA/PWMB 占空比。 */
typedef struct
{
  uint16_t pwm_duty;
  bool input_1;
  bool input_2;
  bool enabled;
} Tb6612InputState;

/**
 * @brief 将一路 TB6612 状态写入具体定时器和 GPIO 的回调。
 * @param enabled false 时板级适配必须输出 PWM=0，并将方向输入置为安全低电平。
 */
typedef bool (*Tb6612WriteInputs)(void *context,
                                  uint16_t pwm_duty,
                                  bool input_1,
                                  bool input_2,
                                  bool enabled);

/** @brief 一路 TB6612 电机通道实例。 */
typedef struct
{
  Tb6612WriteInputs write_inputs;
  void *context;
  bool direction_inverted;
} Tb6612;

/**
 * @brief 将带符号占空比转换成 TB6612 的方向电平和 PWM 占空比。
 * @param signed_duty 范围 -10000..10000，正负号表示方向。
 * @param direction_inverted 是否交换逻辑正反方向。
 * @param zero_mode 零速时选择滑行或主动刹车。
 * @param state 输出状态，不能为 NULL。
 * @return 参数合法返回 true。
 */
bool Tb6612_ComputeState(int16_t signed_duty,
                         bool direction_inverted,
                         Tb6612StopMode zero_mode,
                         Tb6612InputState *state);

/** @brief 绑定底层回调并以滑行状态初始化一路通道。 */
bool Tb6612_Init(Tb6612 *device,
                 Tb6612WriteInputs write_inputs,
                 void *context,
                 bool direction_inverted);

/** @brief 设置 -10000..10000 的带符号输出。 */
bool Tb6612_SetDuty(Tb6612 *device, int16_t signed_duty);

/** @brief 设置滑行或刹车停止状态。 */
bool Tb6612_Stop(Tb6612 *device, Tb6612StopMode mode);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_TEST_TB6612_H */
