/**
 * @file motor_test_config.h
 * @brief 独立电机测试固件的可调参数。
 *
 * 当前主线目标 `JINGFANG_motor_test` 固定按 RZ7889 + AB 相霍尔反馈理解；
 * TB6612 仅为独立兼容测试目标。
 */
#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <stdbool.h>

#if defined(MOTOR_TEST_RZ7889)
/**
 * @brief 是否跳过 DRV3 升降杆动作，1 表示升降杆始终保持双低。
 * @note 当前主线保持为 1；置 0 仅用于恢复“升降杆上升 32 秒后再启动底盘 PID”的备用组合测试。
 */
#define MOTOR_TEST_RZ7889_SKIP_LIFT          1U
/** @brief RZ7889 + AB 霍尔闭环测试的 PID 输出上限为 70%。 */
#define MOTOR_TEST_DUTY                    7000U
/** @brief 当前 RZ7889 主线闭环测试目标转速，单位 milli-rpm，即 40 rpm。 */
#define MOTOR_TEST_TARGET_RPM_MILLI       40000
/** @brief 偏弱的轮速 PI 参数，实际增益为字段值除以 10000。 */
#define MOTOR_TEST_PID_KP                   500
#define MOTOR_TEST_PID_KI                    10
#define MOTOR_TEST_PID_KD                     0
/** @brief 直行开始时的 PID 启动前馈，占输出上限的 45%，用于克服静摩擦。 */
#define MOTOR_TEST_PID_START_DUTY          4500U
/** @brief AB 霍尔轮速反馈超过此年龄即撤销双轮输出，单位 ms。 */
#define MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS  100U
/** @brief 超过 5 rpm 才执行反馈方向一致性检查，避免零速噪声误判。 */
#define MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI 5000
/** @brief 初测机械转速保护阈值，超过 100 rpm 立即停止。 */
#define MOTOR_TEST_PID_OVERSPEED_RPM_MILLI 100000
/**
 * @brief 是否启用“高占空比且无轮速反馈”堵转保护。
 *
 * 当前 RZ7889 主线测试要求连接两路电机和两路 AB 相霍尔编码器。任一路在较高
 * 输出下持续无转速都会中止测试，避免编码器脱落或机械堵转时维持大占空比。
 */
#define MOTOR_TEST_PID_STALL_PROTECTION_ENABLED 1
/** @brief 输出较高但编码器无转速时判定堵转的超时，单位 ms。 */
#define MOTOR_TEST_PID_STALL_TIMEOUT_MS     1000U
/** @brief 堵转检测的最小 PID 输出绝对值。 */
#define MOTOR_TEST_PID_STALL_DUTY_THRESHOLD 6000U
/** @brief 底盘轮速 PID 运行时长；0 表示持续运行，直到复位、断电或保护触发。 */
#define MOTOR_TEST_SEGMENT_MS                 0U
/** @brief 当前默认跳过升降杆，底盘 PID 前不再额外等待。 */
#define MOTOR_TEST_SETTLE_MS                  0U
#else
/** @brief TB6612 兼容测试目标使用 50% 占空比。 */
#define MOTOR_TEST_DUTY                    5000U
#define MOTOR_TEST_TARGET_RPM_MILLI           0
/** @brief TB6612 各开环动作持续 6 秒。 */
#define MOTOR_TEST_SEGMENT_MS              6000U
/** @brief TB6612 各动作切换前保持 coast 1 秒。 */
#define MOTOR_TEST_SETTLE_MS               1000U
#endif
/** @brief DRV1 实际安装方向相反，仅在 RZ7889 动作测试中交换 FI/BI。 */
#if defined(MOTOR_TEST_RZ7889)
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  true
#else
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  false
#endif
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false
/**
 * @brief AB 霍尔编码器计数方向反相配置，必须与对应电机逻辑正方向保持一致。
 * 左侧 DRV1 输出已反相，因此左侧 AB 反馈也同步反相。
 */
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED false
/** @brief 电机轴到车轮轴的减速比，按 30:1 计算。 */
#define MOTOR_TEST_ENCODER_GEAR_RATIO               30U
#define MOTOR_TEST_ENCODER_POLE_PAIRS               12U
/** @brief AB 霍尔每车轮机械圈计数：12 极对 × 四倍频 × 减速比 = 1440。 */
#define MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION \
  (MOTOR_TEST_ENCODER_POLE_PAIRS * 4U * MOTOR_TEST_ENCODER_GEAR_RATIO)
/** @brief 编码器无边沿后归零的超时，单位 ms。 */
#define MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS          1000U
/** @brief 窗口测速至少需要的计数差。 */
#define MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS        2U
/** @brief 编码器诊断串口输出周期，单位 ms。 */
#define MOTOR_TEST_ENCODER_LOG_PERIOD_MS            100U
/** @brief 测试状态机使用的命令安全超时，单位 ms。 */
#define MOTOR_TEST_COMMAND_TIMEOUT_MS       250U

#if defined(MOTOR_TEST_RZ7889) && \
    (MOTOR_TEST_RZ7889_SKIP_LIFT != 0U) && \
    (MOTOR_TEST_RZ7889_SKIP_LIFT != 1U)
#error "MOTOR_TEST_RZ7889_SKIP_LIFT must be 0 or 1"
#endif

#endif /* MOTOR_TEST_CONFIG_H */
