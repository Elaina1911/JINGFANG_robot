/**
 * @file app_config.h
 * @brief JINGFANG Robot 正式产品的唯一编译期配置入口。
 *
 * 本文件只保存跨模块的产品策略、标定值和功能选择。GPIO、复用功能、DMA、
 * 中断和时钟等板级资源必须在 JINGFANG_robot.ioc 及各设备 *_board.c/h 中维护，
 * 不能只修改本文件来换引脚。Tests 目录的实机测试使用各自的 *_test_config.h，
 * 不得把测试参数混入正式产品配置。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/** @name 配置身份
 * @{ */
#define APP_CONFIG_VERSION                      15U /**< v15：延长连续充电至180秒，保留断充估算停充。 */
#define APP_HARDWARE_REVISION             20260801U /**< 当前正式硬件基线：2026-08-01 新板。 */
/** @} */

/** @name 系统周期与协议容量
 * @{ */
#define APP_SYSTEM_PERIOD_MS                    10U /**< 应用安全/控制维护周期，单位 ms。 */
#define APP_COMMAND_TIMEOUT_MS                 250U /**< 运动命令超过该年龄后失效，单位 ms。 */
/** @name 上位机通信 UART 选择
 * @brief 两套 UART 均由 CubeMX 初始化并配置独立 DMA，业务层仅绑定选中的实例。
 * @{ */
#define APP_COMMUNICATION_UART_USART3            3U /**< USART3：PB10/TX、PB11/RX。 */
#define APP_COMMUNICATION_UART_UART8              8U /**< UART8：PE1/TX、PE0/RX。 */
#ifndef APP_COMMUNICATION_UART
#define APP_COMMUNICATION_UART APP_COMMUNICATION_UART_USART3 /**< 正式通信统一使用 USART3。 */
#endif
/** @} */


/* 新底盘协议最大有效载荷，旧名字保留作兼容别名。 */
#define APP_CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH 64U /**< 底盘协议单帧最大 payload，单位 byte。 */
#define APP_PROTOCOL_MAX_FRAGMENT_SIZE          APP_CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH /**< 兼容旧名称的最大 payload 别名。 */
/** @} */

/** @name 底盘运动学与控制器
 * @brief 当前实车尺寸为轮径 130 mm、轮距 300 mm。
 * @{ */
#define APP_WHEEL_DIAMETER_MM                  130U /**< 轮胎名义直径，单位 mm，仅用于标定记录。 */
#define APP_WHEEL_CIRCUMFERENCE_MM             408 /**< 控制运动学使用的实测轮周长，单位 mm。 */
#define APP_TRACK_WIDTH_MM                     300 /**< 左右动力轮接触点间距，单位 mm。 */
#define APP_WHEEL_SPEED_CONTROLLER_FEEDBACK_TIMEOUT_MS 100U /**< 轮速反馈最大允许年龄，单位 ms。 */
#define APP_WHEEL_SPEED_CONTROLLER_KP          1000 /**< 轮速 PID 比例增益，实际值除以 10000；采用最新实车调参结果。 */
#define APP_WHEEL_SPEED_CONTROLLER_KI            20 /**< 轮速 PID 离散积分增益，实际值除以 10000；控制周期为 10 ms。 */
#define APP_WHEEL_SPEED_CONTROLLER_KD             0 /**< 轮速 PID 微分增益，实际值除以 10000。 */
#define APP_WHEEL_SPEED_CONTROLLER_START_DUTY  4500 /**< 非零目标首次进入或换向时的起步前馈，4500 表示 45%。 */
#define APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MIN  -10000 /**< 轮速 PID 最小输出，-10000 表示反向 100%。 */
#define APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MAX   10000 /**< 轮速 PID 最大输出，10000 表示正向 100%。 */
#define APP_HEADING_HOLD_ENABLED              true /**< 是否允许 HOLD_YAW 航向保持。 */
#define APP_HEADING_HOLD_LINEAR_THRESHOLD_MM_PER_S 50 /**< 进入航向保持所需的最小线速度绝对值，单位 mm/s。 */
#define APP_HEADING_HOLD_ANGULAR_DEADBAND_MRAD_PER_S 100 /**< 角速度命令死区，单位 mrad/s。 */
#define APP_HEADING_PID_KP                    1000 /**< 航向 PID 比例增益，实际值除以 10000。 */
#define APP_HEADING_PID_KI                       0 /**< 航向 PID 积分增益，实际值除以 10000。 */
#define APP_HEADING_PID_KD                       0 /**< 航向 PID 微分增益，实际值除以 10000。 */
#define APP_HEADING_PID_OUTPUT_MIN            -500 /**< 航向修正角速度下限，单位 mrad/s。 */
#define APP_HEADING_PID_OUTPUT_MAX             500 /**< 航向修正角速度上限，单位 mrad/s。 */
#define APP_MAX_WHEEL_RPM_MILLI             160000 /**< 单轮目标硬上限，160000=160 rpm；直行/转向叠加后仍不得超过。 */
#define APP_MAX_LINEAR_MM_PER_S              1088 /**< 直线速度硬上限，按 160 rpm × 408 mm / 60 = 1088 mm/s。 */
#define APP_MAX_ANGULAR_MRAD_PER_S           1000 /**< 底盘角速度硬上限，单位 mrad/s。 */
#define APP_MAX_LINEAR_ACCEL_MM_PER_S2      25000U /**< 线速度变化率硬上限，单位 mm/s²。 */
#define APP_MAX_ANGULAR_ACCEL_MRAD_PER_S2   50000U /**< 角速度变化率硬上限，单位 mrad/s²。 */
#define APP_MANUAL_AXIS_DEADZONE                50 /**< 手动摇杆中位死区，归一化轴量程为 ±1000。 */
/** @} */

/**
 * @brief 正式应用自动运动输出门禁。
 *
 * 1 表示正式 App 接受 ACTIVE、MANUAL 和 DOCK_ASSIST 使能请求。当前建图调试
 * 配置不因 ToF 离线或探测到障碍自动停车，但急停、命令超时、关键故障和最终
 * PWM 安全闸门仍不可绕过。独立 Tests/MotorTest 不使用此门禁。
 */
#define APP_MOTION_OUTPUT_ENABLED             1U

/** @name 升降杆控制
 * @brief DRV3 使用 PA1/FI、PA0/BI；运行命令必须周期刷新，断链自动双低。
 * @{ */
#define APP_LIFT_DEFAULT_HOLD_MS              300U /**< hold_ms=0 时采用的默认有效期。 */
#define APP_LIFT_MIN_HOLD_MS                   50U /**< 非停止命令最短有效期。 */
#define APP_LIFT_MAX_HOLD_MS                 1000U /**< 非停止命令最长有效期，禁止单帧长时间保持。 */
/** @} */

/** @name 建图调试运动策略
 * @brief 传感器仍初始化、采样、上报故障和遥测，但不阻断人工遥控运动。
 * @{ */
#define APP_IMU_HEALTH_BLOCKS_MOTION          false /**< IMU 离线仅诊断，不阻断运动。 */
#define APP_TOF_HEALTH_BLOCKS_MOTION          false /**< ToF 离线仅诊断，不阻断运动。 */
#define APP_TOF_OBSTACLE_BLOCKS_MOTION        false /**< ToF 障碍物仅上报，不自动停车。 */
/** @} */

/** @name 反馈源与方向
 * @{ */
/** @brief 轮速反馈源选择值；产品只在此处切换 AB 霍尔或 MT6701。 */
#define APP_WHEEL_FEEDBACK_AB_HALL              0U
#define APP_WHEEL_FEEDBACK_MT6701               1U
#define APP_WHEEL_FEEDBACK_SOURCE               APP_WHEEL_FEEDBACK_AB_HALL /**< 当前正式反馈：两路 AB 霍尔。 */
/* 兼容旧代码/外部脚本的派生别名，业务代码统一使用 APP_WHEEL_FEEDBACK_SOURCE。 */
#define APP_USE_MAGNETIC_ENCODER \
  (APP_WHEEL_FEEDBACK_SOURCE == APP_WHEEL_FEEDBACK_MT6701)

/* 首轮离地实测确认 DRV1 安装方向与逻辑正方向相反，DRV2 保持默认方向。 */
#define APP_MOTOR_LEFT_DIRECTION_INVERTED true /**< 左电机逻辑正方向反相。 */
#define APP_MOTOR_RIGHT_DIRECTION_INVERTED false /**< 右电机逻辑正方向是否反相。 */
#define APP_ENCODER_LEFT_DIRECTION_INVERTED true  /**< 左编码器计数方向是否反相。 */
#define APP_ENCODER_RIGHT_DIRECTION_INVERTED false /**< 右编码器计数方向是否反相。 */
/** @} */

/** @name 串口 IMU
 * @{ */
#define APP_IMU_TARGET_BAUDRATE             921600U /**< USART2 IMU 固定运行波特率。 */
#define APP_IMU_BOOT_PROBE_MS                 300U /**< 启动后等待首帧的探测窗口，单位 ms。 */
#define APP_IMU_RETRY_DELAY_MS              1000U /**< DMA/串口恢复失败后的重试间隔，单位 ms。 */
#define APP_IMU_SAMPLE_TIMEOUT_MS            100U /**< 连续无有效报告帧后判故障的阈值，单位 ms。 */
#define APP_IMU_COMMAND_TIMEOUT_MS            20U /**< 配置命令发送超时，单位 ms。 */
#define APP_IMU_REPORT_FLAGS                  0x1FU /**< IMU 主动上报字段位图，当前开启全量基础数据。 */
#define APP_IMU_RETURN_RATE_CODE              0x00U /**< IMU 上报频率编码，0x00 对应 250 Hz。 */
/** @} */

/** @name ToF 避障
 * @{ */
#define APP_OBSTACLE_POLL_PERIOD_MS            10U /**< ToF 轮询任务周期，单位 ms。 */
#define APP_OBSTACLE_SAMPLE_TIMEOUT_MS        150U /**< 单路样本最大允许年龄，单位 ms。 */
#define APP_OBSTACLE_RECOVERY_INITIAL_DELAY_MS 500U /**< ToF 启动/读错后的初始退避，单位 ms。 */
#define APP_OBSTACLE_RECOVERY_MAX_DELAY_MS   5000U /**< ToF 指数退避最大值，单位 ms。 */
#define APP_OBSTACLE_FRONT_STOP_DISTANCE_MM     50U /**< 左前/中前/右前进入阻挡的距离阈值，单位 mm。 */
#define APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM  51U /**< 前方三路距离大于 50 mm 时解除阻挡。 */
#define APP_OBSTACLE_SIDE_STOP_DISTANCE_MM      50U /**< 左右正侧向进入阻挡的距离阈值，单位 mm。 */
#define APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM   51U /**< 左右正侧向距离大于 50 mm 时解除阻挡。 */
/** @} */

/** @name 3S 锂电电压诊断（试车参数，告警不自动停车）
 * @{ */
#define APP_BATTERY_SAMPLE_PERIOD_MS            20U /**< 32 个样本约 640 ms。 */
#define APP_BATTERY_SAMPLE_TIMEOUT_MS         2000U
#define APP_BATTERY_RETRY_MS                  1000U
#define APP_BATTERY_REFERENCE_MV              3300U /**< 待万用表标定。 */
#define APP_BATTERY_LOW_MV                   10800U
#define APP_BATTERY_CRITICAL_MV              10200U
#define APP_BATTERY_RECOVERY_MV                300U
#define APP_BATTERY_ALARM_CONFIRM_BATCHES        3U
#define APP_BATTERY_CHARGE_PRESENT_MV        11500U /**< 仅表示外部输入有电。 */
#define APP_BATTERY_CHARGE_RELEASE_MV        11000U
/** 充电使能需在新鲜采样与待机/静止条件下连续确认；退出条件立即关断。 */
#define APP_CHARGE_QUALIFY_MS                   500U
#define APP_CHARGE_SAMPLE_TIMEOUT_MS            100U
#define APP_CHARGE_CONTROL_TIMEOUT_MS           100U
#define APP_CHARGE_MOS_OFF_SETTLE_MS             50U /**< Q6 栅极 10k/1uF，关断至少等待 5 个 RC。 */
#define APP_CHARGE_INPUT_ENABLE_MV            13000U /**< IP2365 欠压点 12.75 V，启动留 250 mV 余量。 */
#define APP_CHARGE_INPUT_RELEASE_MV           12750U /**< 低于欠压点立即关闭 PG6。 */
#define APP_CHARGE_STOPPED_RPM_MILLI           1000 /**< 轮速绝对值 ≤1 rpm 视为静止。 */
#define APP_CHARGE_VOLTAGE_STOP_MV            12550U /**< 3S 电压达标停充，非电流确认充满。 */
#define APP_CHARGE_VOLTAGE_CONFIRM_MS         30000U
#define APP_CHARGE_INPUT_REMOVAL_RESET_MS       500U /**< 拔掉输入持续有效确认后解除停充锁存。 */
#define APP_CHARGE_MEASURE_INTERVAL_MS       180000U /**< 累计使能时间；关断不累计。 */
#define APP_CHARGE_MEASURE_SETTLE_MS           2000U /**< 断充后最短静置，仍需新批次稳定检查。 */
#define APP_CHARGE_MEASURE_TIMEOUT_MS         10000U
#define APP_CHARGE_VOLTAGE_SAMPLE_TIMEOUT_MS   1000U /**< 断充确认只使用持续更新的批次。 */
#define APP_BATTERY_STABLE_DELTA_MV              20U /**< 相邻断充批次最大差值。 */
#define APP_BATTERY_STABLE_SPREAD_MV             50U /**< 单批最大极差，含被剔除的极值。 */
#define APP_BATTERY_REPORT_TIMEOUT_MS        210000U /**< 充电中缓存断充电量的最大年龄。 */
/** @} */

/** @name 通信轮询与遥测节拍
 * @{ */
#define APP_COMMUNICATION_POLL_MS              10U /**< 通信任务无事件时的最长期限，单位 ms。 */
#define APP_TELEMETRY_BASE_STATE_PERIOD_MS    100U /**< 基础状态遥测周期，单位 ms。 */
#define APP_TELEMETRY_WHEEL_ODOM_PERIOD_MS     20U /**< 轮速/里程计遥测周期，单位 ms。 */
#define APP_TELEMETRY_IMU_PERIOD_MS            20U /**< IMU 遥测周期，单位 ms。 */
#define APP_TELEMETRY_TOF_PERIOD_MS            50U /**< ToF 遥测周期，单位 ms。 */
#define APP_TELEMETRY_BATTERY_PERIOD_MS      1000U /**< 电池快照遥测周期，单位 ms。 */
/** @} */

/** @name AB 霍尔反馈标定
 * @brief 仅在 APP_WHEEL_FEEDBACK_SOURCE 为 AB_HALL 时参与正式反馈。
 * @{ */
#define APP_ENCODER_POLE_PAIRS                12U /**< AB 霍尔电机极对数。 */
#define APP_ENCODER_GEAR_RATIO                56U /**< 电机轴到车轮轴的减速比，按 56:1 计算。 */
#define APP_ENCODER_COUNTS_PER_REVOLUTION \
  (APP_ENCODER_POLE_PAIRS * 4U * APP_ENCODER_GEAR_RATIO) /**< 每车轮机械圈计数。 */
#define APP_ENCODER_STOP_TIMEOUT_MS          1000U /**< 无新边沿判定停止的超时，单位 ms。 */
#define APP_ENCODER_SPEED_WINDOW_MIN_COUNTS     2U /**< 窗口测速采用的最小计数差。 */
/** @} */

/* 下列检查在预处理阶段阻止明显危险或自相矛盾的产品配置进入固件。 */
#if (APP_CONFIG_VERSION == 0U) || (APP_HARDWARE_REVISION == 0U)
#error "APP config identity must be non-zero"
#endif

#if (APP_SYSTEM_PERIOD_MS == 0U) || (APP_COMMAND_TIMEOUT_MS < APP_SYSTEM_PERIOD_MS)
#error "APP command timeout must cover at least one system period"
#endif
#if (APP_COMMUNICATION_UART != APP_COMMUNICATION_UART_USART3) && \
    (APP_COMMUNICATION_UART != APP_COMMUNICATION_UART_UART8)
#error "APP_COMMUNICATION_UART must select USART3 or UART8"
#endif


#if (APP_CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH == 0U) || \
    (APP_CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH > 64U)
#error "APP chassis protocol payload length must be in 1..64"
#endif

#if (APP_WHEEL_DIAMETER_MM == 0U) || (APP_WHEEL_CIRCUMFERENCE_MM <= 0) || \
    (APP_TRACK_WIDTH_MM <= 0)
#error "APP chassis geometry must be positive"
#endif

#if (APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MIN >= APP_WHEEL_SPEED_CONTROLLER_OUTPUT_MAX) || \
    (APP_HEADING_PID_OUTPUT_MIN >= APP_HEADING_PID_OUTPUT_MAX)
#error "APP PID output limits are invalid"
#endif

#if (APP_MAX_WHEEL_RPM_MILLI <= 0) || (APP_MAX_LINEAR_MM_PER_S <= 0) || \
    (APP_MAX_ANGULAR_MRAD_PER_S <= 0) || \
    (APP_MAX_LINEAR_ACCEL_MM_PER_S2 == 0U) || \
    (APP_MAX_ANGULAR_ACCEL_MRAD_PER_S2 == 0U) || \
    (APP_MANUAL_AXIS_DEADZONE < 0) || \
    (APP_MANUAL_AXIS_DEADZONE >= 1000)
#error "APP speed and acceleration limits must be positive"
#endif

#if (APP_MOTION_OUTPUT_ENABLED > 1U) || \
    ((APP_WHEEL_FEEDBACK_SOURCE != APP_WHEEL_FEEDBACK_AB_HALL) && \
     (APP_WHEEL_FEEDBACK_SOURCE != APP_WHEEL_FEEDBACK_MT6701))
#error "APP feature selections must be 0 or 1"
#endif

#if (APP_LIFT_MIN_HOLD_MS == 0U) || \
    (APP_LIFT_DEFAULT_HOLD_MS < APP_LIFT_MIN_HOLD_MS) || \
    (APP_LIFT_DEFAULT_HOLD_MS > APP_LIFT_MAX_HOLD_MS) || \
    (APP_LIFT_MAX_HOLD_MS > UINT16_MAX)
#error "APP lift command hold range is invalid"
#endif

#if (APP_IMU_TARGET_BAUDRATE == 0U) || (APP_IMU_SAMPLE_TIMEOUT_MS == 0U) || \
    ((APP_IMU_REPORT_FLAGS & ~0x1FU) != 0U)
#error "APP IMU configuration is invalid"
#endif

#if (APP_OBSTACLE_POLL_PERIOD_MS == 0U) || \
    (APP_OBSTACLE_SAMPLE_TIMEOUT_MS < APP_OBSTACLE_POLL_PERIOD_MS) || \
    (APP_OBSTACLE_RECOVERY_MAX_DELAY_MS < APP_OBSTACLE_RECOVERY_INITIAL_DELAY_MS) || \
    (APP_OBSTACLE_FRONT_RELEASE_DISTANCE_MM <= APP_OBSTACLE_FRONT_STOP_DISTANCE_MM) || \
    (APP_OBSTACLE_SIDE_RELEASE_DISTANCE_MM <= APP_OBSTACLE_SIDE_STOP_DISTANCE_MM)
#error "APP obstacle timing or hysteresis configuration is invalid"
#endif

#if (APP_COMMUNICATION_POLL_MS == 0U) || \
    (APP_TELEMETRY_BASE_STATE_PERIOD_MS == 0U) || \
    (APP_TELEMETRY_WHEEL_ODOM_PERIOD_MS == 0U) || \
    (APP_TELEMETRY_IMU_PERIOD_MS == 0U) || \
    (APP_TELEMETRY_TOF_PERIOD_MS == 0U)
#error "APP communication periods must be non-zero"
#endif

#if (APP_BATTERY_SAMPLE_PERIOD_MS == 0U) || \
    (APP_BATTERY_SAMPLE_TIMEOUT_MS <= APP_BATTERY_SAMPLE_PERIOD_MS * 32U) || \
    (APP_BATTERY_RETRY_MS == 0U) || (APP_TELEMETRY_BATTERY_PERIOD_MS == 0U)
#error "APP battery timing is invalid"
#endif

#if (APP_CHARGE_QUALIFY_MS == 0U) || \
    (APP_CHARGE_SAMPLE_TIMEOUT_MS <= APP_BATTERY_SAMPLE_PERIOD_MS) || \
    (APP_CHARGE_CONTROL_TIMEOUT_MS <= APP_SYSTEM_PERIOD_MS) || \
    (APP_CHARGE_MOS_OFF_SETTLE_MS < 50U) || (APP_CHARGE_STOPPED_RPM_MILLI < 0) || \
    (APP_CHARGE_INPUT_ENABLE_MV <= APP_CHARGE_INPUT_RELEASE_MV) || \
    (APP_CHARGE_VOLTAGE_STOP_MV < 12000U) || (APP_CHARGE_VOLTAGE_STOP_MV > 12600U) || \
    (APP_CHARGE_VOLTAGE_CONFIRM_MS == 0U) || (APP_CHARGE_INPUT_REMOVAL_RESET_MS == 0U) || \
    (APP_CHARGE_MEASURE_INTERVAL_MS == 0U) || (APP_CHARGE_MEASURE_SETTLE_MS < APP_CHARGE_MOS_OFF_SETTLE_MS) || \
    (APP_CHARGE_MEASURE_TIMEOUT_MS <= APP_CHARGE_MEASURE_SETTLE_MS + APP_BATTERY_SAMPLE_PERIOD_MS * 64U) || \
    (APP_CHARGE_VOLTAGE_SAMPLE_TIMEOUT_MS <= APP_BATTERY_SAMPLE_PERIOD_MS * 32U) || \
    (APP_BATTERY_STABLE_DELTA_MV == 0U) || (APP_BATTERY_STABLE_SPREAD_MV == 0U) || \
    (APP_BATTERY_REPORT_TIMEOUT_MS <= APP_CHARGE_MEASURE_INTERVAL_MS + APP_CHARGE_MEASURE_TIMEOUT_MS)
#error "APP charge timing is invalid"
#endif

#if (APP_ENCODER_POLE_PAIRS == 0U) || (APP_ENCODER_GEAR_RATIO == 0U) || \
    (APP_ENCODER_SPEED_WINDOW_MIN_COUNTS == 0U) || \
    (APP_ENCODER_SPEED_WINDOW_MIN_COUNTS > APP_ENCODER_COUNTS_PER_REVOLUTION)
#error "APP AB encoder calibration is invalid"
#endif

#endif /* APP_CONFIG_H */
