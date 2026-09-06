/**
 * @file motor_test_config.h
 * @brief 独立电机测试固件的可调参数。
 *
 * 当前主线 `JINGFANG_motor_test` = RZ7889 + AB 相霍尔 + 轮速 PID。
 * MotorTest 以现场调参和诊断为优先：运行过程中发现霍尔方向异常、反馈超速、
 * 疑似堵转或反馈短暂不可用时，将异常压缩进周期 PID 行的 diag 位图，不因这些
 * 诊断项自动结束运行。USART3 同时接受速度和 PID 在线调节命令。
 *
 * 这里把“PID 起步前馈”和“诊断 fallback”明确拆开：正常闭环起步仍使用较温和
 * 的 45% 前馈；当霍尔/闭环暂时不可用时，为了验证 PWM、RZ7889 和电机后级，
 * fallback 使用 90% 的固定诊断占空比。90% 同时也是当前 MotorTest 的总输出上限。
 */
#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <stdbool.h>

#if defined(MOTOR_TEST_RZ7889)
/** @brief 1=跳过 DRV3 升降杆；当前底盘主线测试保持为 1。 */
#define MOTOR_TEST_RZ7889_SKIP_LIFT          1U
/** @brief RZ7889/PID 允许的总输出绝对上限；10000=100%，当前 9000=90%。 */
#define MOTOR_TEST_DUTY                    9000U
/** @brief 左右轮目标速度，单位 milli-rpm；40000=40 rpm。 */
#define MOTOR_TEST_TARGET_RPM_MILLI       40000
/** @brief 增量式 PID 参数，实际增益按控制器约定除以 10000。 */
#define MOTOR_TEST_PID_KP                   500
#define MOTOR_TEST_PID_KI                    10
#define MOTOR_TEST_PID_KD                     0
/**
 * @brief PID 正常起步前馈，4500=45%。
 *
 * 这个宏只负责“反馈正常、准备进入 PID”时的初始输出，不再兼任 fallback。
 * 这样可以避免正常闭环刚起步就直接给到 90%。
 */
#define MOTOR_TEST_PID_START_DUTY          4500U
/**
 * @brief 反馈异常/闭环不可用时的固定诊断输出，9000=90%。
 *
 * 目的不是让控制更稳，而是让现场能明确验证：CTRL 已请求高占空比以后，TIM2/
 * TIM3 CCR、PA7/PA6/PA3/PA2、RZ7889 FI/BI 和电机后级到底有没有动作。
 * 进入 fallback 后仍持续输出精简 PID/速度/霍尔遥测，不自动停机。目标为零时
 * fallback 也输出零，保证 stop 命令不会因反馈异常重新驱动电机。
 */
#define MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY 9000U
/**
 * @brief PID 反馈新鲜度阈值，单位 ms。
 * @note 超过该时间会进入诊断 fallback 并报警，但 MotorTest 不因此自动结束。
 */
#define MOTOR_TEST_PID_FEEDBACK_TIMEOUT_MS  100U
/** @brief 速度绝对值超过 5 rpm 后才判断并报告反馈方向异常。 */
#define MOTOR_TEST_PID_DIRECTION_CHECK_RPM_MILLI 5000
/**
 * @brief 反馈超速诊断阈值；100000=100 rpm。
 * @note 这是串口诊断阈值，不是 MotorTest 的自动停机阈值。
 */
#define MOTOR_TEST_PID_OVERSPEED_RPM_MILLI 100000
/** @brief 1=启用疑似堵转诊断；只报警，不自动结束测试。 */
#define MOTOR_TEST_PID_STALL_DIAGNOSTIC_ENABLED 1
/** @brief 疑似堵转持续多久后升级为 persistent_stall 报警，单位 ms。 */
#define MOTOR_TEST_PID_STALL_TIMEOUT_MS     1000U
/** @brief 疑似堵转判断使用的最小输出绝对值，6000=60%。 */
#define MOTOR_TEST_PID_STALL_DUTY_THRESHOLD 6000U
/** @brief RZ7889 测试时长；0=持续运行，直到人工复位/断电。 */
#define MOTOR_TEST_SEGMENT_MS                 0U
/** @brief PID 开始前 coast 等待时间；当前默认 0。 */
#define MOTOR_TEST_SETTLE_MS                  0U
#else
/** @brief TB6612 兼容目标使用 50% 开环占空比。 */
#define MOTOR_TEST_DUTY                    5000U
#define MOTOR_TEST_TARGET_RPM_MILLI           0
#define MOTOR_TEST_SEGMENT_MS              6000U
#define MOTOR_TEST_SETTLE_MS               1000U
#endif

/* ========================================================================== */
/* 现场最常改的 4 个方向宏：测试人员只想改方向时优先看这里。                 */
/* ========================================================================== */

/**
 * @brief 电机物理方向反相。
 *
 * 轮子实际转反时改这里。它改变 RZ7889 FI/BI 的逻辑方向，不改变霍尔计数方向。
 */
#if defined(MOTOR_TEST_RZ7889)
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  true
#else
#define MOTOR_TEST_LEFT_DIRECTION_INVERTED  false
#endif
#define MOTOR_TEST_RIGHT_DIRECTION_INVERTED false

/**
 * @brief AB 霍尔反馈方向反相。
 *
 * 轮子物理方向已经正确、但串口 rpm 正负号相反时改这里。不要为了消除日志报警
 * 同时把电机方向和霍尔方向一起反相，否则可能掩盖真实物理方向问题。
 */
#define MOTOR_TEST_ENCODER_LEFT_DIRECTION_INVERTED  true
#define MOTOR_TEST_ENCODER_RIGHT_DIRECTION_INVERTED false

/** @brief 电机轴到车轮轴减速比，当前按 30:1。 */
#define MOTOR_TEST_ENCODER_GEAR_RATIO               30U
/** @brief 电机霍尔磁极对数，当前按 12 极对。 */
#define MOTOR_TEST_ENCODER_POLE_PAIRS               12U
/** @brief 每车轮机械圈四倍频计数：12 × 4 × 30 = 1440。 */
#define MOTOR_TEST_ENCODER_COUNTS_PER_REVOLUTION \
  (MOTOR_TEST_ENCODER_POLE_PAIRS * 4U * MOTOR_TEST_ENCODER_GEAR_RATIO)
/** @brief 无新边沿后速度估算归零时间，单位 ms。 */
#define MOTOR_TEST_ENCODER_STOP_TIMEOUT_MS          1000U
/** @brief 窗口测速至少需要的计数差。 */
#define MOTOR_TEST_ENCODER_WINDOW_MIN_COUNTS        2U
/** @brief PID/速度/霍尔精简遥测输出间隔，单位 ms；200 ms 即 5 Hz。 */
#define MOTOR_TEST_ENCODER_LOG_PERIOD_MS             200U
/** @brief RobotState 命令新鲜度超时，测试循环会持续刷新。 */
#define MOTOR_TEST_COMMAND_TIMEOUT_MS                250U

#if defined(MOTOR_TEST_RZ7889) && \
    (MOTOR_TEST_RZ7889_SKIP_LIFT != 0U) && \
    (MOTOR_TEST_RZ7889_SKIP_LIFT != 1U)
#error "MOTOR_TEST_RZ7889_SKIP_LIFT must be 0 or 1"
#endif

#if defined(MOTOR_TEST_RZ7889) && \
    (MOTOR_TEST_PID_STALL_DIAGNOSTIC_ENABLED != 0) && \
    (MOTOR_TEST_PID_STALL_DIAGNOSTIC_ENABLED != 1)
#error "MOTOR_TEST_PID_STALL_DIAGNOSTIC_ENABLED must be 0 or 1"
#endif

#if defined(MOTOR_TEST_RZ7889) && \
    (MOTOR_TEST_PID_START_DUTY > MOTOR_TEST_DUTY)
#error "MOTOR_TEST_PID_START_DUTY must not exceed MOTOR_TEST_DUTY"
#endif

#if defined(MOTOR_TEST_RZ7889) && \
    (MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY > MOTOR_TEST_DUTY)
#error "MOTOR_TEST_DIAGNOSTIC_FALLBACK_DUTY must not exceed MOTOR_TEST_DUTY"
#endif

#endif /* MOTOR_TEST_CONFIG_H */
