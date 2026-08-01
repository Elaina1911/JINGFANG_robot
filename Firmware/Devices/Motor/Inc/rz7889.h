/**
 * @file rz7889.h
 * @brief 与 STM32 引脚无关的 RZ7889 FI/BI 方向和停机逻辑接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef RZ7889_H
#define RZ7889_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief RZ7889 输入归一化占空比的绝对上限，10000 表示 100%。 */
#define RZ7889_DUTY_MAX 10000U

/** @brief 零占空比时的停机策略：滑行或主动刹车。 */
typedef enum
{
  RZ7889_STOP_COAST = 0,
  RZ7889_STOP_BRAKE
} Rz7889StopMode;

/** @brief 发送给 FI/BI 两个输入端的非负 PWM 占空比。 */
typedef struct
{
  /** FI 输入端的非负 PWM 占空比，范围 0..10000。 */
  uint16_t fi_duty;
  /** BI 输入端的非负 PWM 占空比，范围 0..10000。 */
  uint16_t bi_duty;
} Rz7889InputDuty;

/**
 * @brief 板级适配回调，将两个输入占空比写入具体定时器通道。
 * @return HAL/硬件写入成功返回 true。
 */
typedef bool (*Rz7889WriteInputs)(void *context,
                                  uint16_t fi_duty,
                                  uint16_t bi_duty);

/**
 * @brief 与具体引脚解耦的 RZ7889 逻辑驱动对象。
 * @param direction_inverted true 时交换正反方向的 FI/BI 映射。
 */
typedef struct
{
  /** 板级 PWM 写入回调；由 motor_board.c 绑定具体定时器通道。 */
  Rz7889WriteInputs write_inputs;
  /** 回调使用的板级上下文。 */
  void *context;
  /** 是否交换正反方向的 FI/BI 映射。 */
  bool direction_inverted;
} Rz7889;

/**
 * @brief 将有符号速度控制量转换成互斥的 FI/BI 输入。
 *
 * 正值默认驱动 FI，负值默认驱动 BI；零值按 zero_mode 选择两路清零或主动
 * 刹车。函数只做数学映射，不访问 HAL，也不执行输出回调。
 */
bool Rz7889_ComputeInputs(int16_t signed_duty,
                          bool direction_inverted,
                          Rz7889StopMode zero_mode,
                          Rz7889InputDuty *inputs);

/**
 * @brief 初始化驱动对象并立即写入安全的零输出。
 * @return 参数为空、回调为空或首次写入失败时返回 false。
 */
bool Rz7889_Init(Rz7889 *device,
                 Rz7889WriteInputs write_inputs,
                 void *context,
                 bool direction_inverted);
/** @brief 写入一个有符号占空比，并保证 FI/BI 不会同时有效。 */
bool Rz7889_SetDuty(Rz7889 *device, int16_t signed_duty);
/** @brief 按指定模式停止单路驱动器。 */
bool Rz7889_Stop(Rz7889 *device, Rz7889StopMode mode);

#ifdef __cplusplus
}
#endif

#endif /* RZ7889_H */
