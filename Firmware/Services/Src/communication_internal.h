/**
 * @file communication_internal.h
 * @brief 通信子模块共享上下文、协议编解码和遥测调度的内部接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef COMMUNICATION_INTERNAL_H
#define COMMUNICATION_INTERNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdatomic.h>
#include <stdint.h>

#include "chassis_kinematics.h"
#include "chassis_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 上位机时间同步有效期，单位 ms。 */
#define COMMUNICATION_TIME_SYNC_VALID_MS       5000U

#define COMMUNICATION_MODE_STANDBY             0U
#define COMMUNICATION_MODE_ACTIVE              1U
#define COMMUNICATION_MODE_MANUAL              2U
#define COMMUNICATION_MODE_DOCK_ASSIST         3U
#define COMMUNICATION_MODE_FAULT_RESET         4U
#define COMMUNICATION_MODE_ESTOP_ASSERT        5U
#define COMMUNICATION_MODE_ESTOP_RELEASE       6U

/** @brief 运行时参数 ID；当前只实现内存中的参数，不承诺非易失保存。 */
#define COMMUNICATION_PARAM_WHEEL_BASE_MM     UINT16_C(0x0001)
#define COMMUNICATION_PARAM_WHEEL_RADIUS_MM   UINT16_C(0x0002)
#define COMMUNICATION_PARAM_LEFT_INVERT       UINT16_C(0x0003)
#define COMMUNICATION_PARAM_RIGHT_INVERT      UINT16_C(0x0004)
#define COMMUNICATION_PARAM_TOF_FRONT_STOP    UINT16_C(0x0030)
#define COMMUNICATION_PARAM_TOF_FRONT_RELEASE UINT16_C(0x0031)
#define COMMUNICATION_PARAM_TOF_SIDE_STOP     UINT16_C(0x0032)
#define COMMUNICATION_PARAM_TOF_SIDE_RELEASE  UINT16_C(0x0033)
#define COMMUNICATION_PARAM_BATTERY_LOW       UINT16_C(0x0040)
#define COMMUNICATION_PARAM_BATTERY_CRITICAL  UINT16_C(0x0041)
#define COMMUNICATION_PARAM_BATTERY_ADC_RAW   UINT16_C(0x0042)
#define COMMUNICATION_PARAM_CHARGE_ADC_RAW    UINT16_C(0x0043)
#define COMMUNICATION_PARAM_ADC_REFERENCE_MV  UINT16_C(0x0044)
#define COMMUNICATION_PARAM_BATTERY_ADC_STATUS UINT16_C(0x0045)
#define COMMUNICATION_PARAM_BATTERY_SAMPLE_AGE UINT16_C(0x0046)
#define COMMUNICATION_PARAM_CHARGE_VOLTAGE_MV UINT16_C(0x0047)
#define COMMUNICATION_PARAM_CHARGE_CONTROL_STATUS UINT16_C(0x0048)
#define COMMUNICATION_PARAM_CHARGE_VOLTAGE_STOP UINT16_C(0x0049)
#define COMMUNICATION_PARAM_CHARGE_VOLTAGE_CONFIRM UINT16_C(0x004A)
#define COMMUNICATION_PARAM_CHARGE_REMOVAL_RESET UINT16_C(0x004B)
#define COMMUNICATION_PARAM_TOF_DIAG_FIRST UINT16_C(0x0060)
#define COMMUNICATION_PARAM_TOF_DIAG_LAST  UINT16_C(0x0067)
#define COMMUNICATION_PARAM_COMMAND_TIMEOUT   UINT16_C(0x0050)
#define COMMUNICATION_PARAM_TELEMETRY_PERIOD  UINT16_C(0x0051)
#define COMMUNICATION_PARAM_WHEEL_ODOM_PERIOD UINT16_C(0x0052)
#define COMMUNICATION_PARAM_IMU_PERIOD        UINT16_C(0x0053)

#define COMMUNICATION_PARAM_VALUE_FLAG_APPLIED   UINT8_C(0x02)
#define COMMUNICATION_PARAM_VALUE_FLAG_READ_ONLY UINT8_C(0x04)

/** @brief CMD_PARAM_SET 写入行为标志，定义见 Docs/uart_protocol_v2.md。 */
#define COMMUNICATION_PARAM_SET_FLAG_SAVE       UINT8_C(0x01)
#define COMMUNICATION_PARAM_SET_FLAG_VERIFY     UINT8_C(0x04)
#define COMMUNICATION_PARAM_SET_FLAG_RESERVED   UINT8_C(0xF8)

/**
 * @brief 通信服务的共享运行状态。
 *
 * 该结构只在通信服务内部使用，由接收、参数和遥测三个模块共享；
 * 不向应用层暴露，避免业务代码直接依赖通信实现细节。
 */
typedef struct
{
  ChassisProtocolParser parser;
  ChassisKinematicsConfig kinematics; /**< 轮径/轮距配置，长度单位 mm。 */
  ChassisCommand command; /**< 最近一次通过序列号检查的最新命令。 */
  uint8_t telemetry_sequence; /**< 遥测帧序号，按发送成功与否独立递增。 */
  uint8_t current_mode; /**< 当前通信模式，取 COMMUNICATION_MODE_*。 */
  uint8_t current_source; /**< 当前命令来源标识，供基线遥测诊断。 */
  bool motion_armed; /**< 模式允许且急停已释放时才为 true。 */
  bool started; /**< 通信服务已完成底层串口和解析器启动。 */
  bool time_sync_valid; /**< 最近一次时间同步仍在有效窗口内。 */
  uint64_t last_time_sync_unix_ms; /**< 上位机提供的 Unix 时间，单位 ms。 */
  uint32_t time_sync_valid_until_ms; /**< 本地 tick 截止时间，按 uint32_t 回绕比较。 */
  uint32_t command_timeout_ms; /**< 运动命令新鲜度超时，单位 ms。 */
  uint32_t telemetry_base_period_ms; /**< 基础状态遥测周期，单位 ms。 */
  uint32_t telemetry_wheel_period_ms; /**< 轮式里程计周期，单位 ms。 */
  uint32_t telemetry_imu_period_ms; /**< IMU 遥测周期，单位 ms。 */
  uint32_t telemetry_tof_period_ms; /**< 五路 ToF 遥测周期，单位 ms。 */
  uint32_t next_base_state_ms; /**< 下一次基础状态发送截止 tick。 */
  uint32_t next_wheel_odom_ms; /**< 下一次轮速/里程计发送截止 tick。 */
  uint32_t next_imu_ms; /**< 下一次 IMU 发送截止 tick。 */
  uint32_t next_tof_ms; /**< 下一次 ToF 发送截止 tick。 */
  uint32_t next_battery_ms; /**< 下一次电池快照发送截止 tick。 */
  uint32_t last_command_frame_ms; /**< 最近一次接受命令的本地 tick。 */
  uint8_t last_command_frame_seq; /**< 最近一次接受命令的 8 位序列号。 */
  bool last_command_frame_valid; /**< 是否已经接受过可用于新旧比较的命令。 */
} CommunicationContext;

/** @brief 协议回调传入的任务上下文，避免在 ISR 中读取系统时钟。 */
typedef struct
{
  uint32_t now_ms;
} CommunicationFrameContext;

/** @brief 8 位命令序号相对最近接受序号的分类结果。 */
typedef enum
{
  COMMUNICATION_COMMAND_SEQUENCE_NEW = 0,
  COMMUNICATION_COMMAND_SEQUENCE_DUPLICATE,
  COMMUNICATION_COMMAND_SEQUENCE_STALE
} CommunicationCommandSequenceState;

extern CommunicationContext communication_context;
extern const ChassisKinematicsConfig communication_kinematics;
extern _Atomic uint32_t communication_uart_error_events;
extern _Atomic uint32_t communication_dma_overrun_bytes;

/** @brief 将无符号 16 位值按协议小端序写入两个字节。 */
void Communication_WriteU16Le(uint8_t *buffer, uint16_t value);
/** @brief 将有符号 16 位值按补码小端序写入两个字节。 */
void Communication_WriteI16Le(uint8_t *buffer, int16_t value);
/** @brief 将无符号 32 位值按协议小端序写入四个字节。 */
void Communication_WriteU32Le(uint8_t *buffer, uint32_t value);
/** @brief 将有符号 32 位值按补码小端序写入四个字节。 */
void Communication_WriteI32Le(uint8_t *buffer, int32_t value);
/** @brief 将毫秒值限制到遥测协议的 uint16_t 表示范围。 */
uint32_t Communication_ClampElapsedToU16(uint32_t value);
/**
 * @brief 计算并钳位并发快照年龄；快照时间略晚于采样时刻时返回 0。
 *
 * @note 使用有符号差值同时兼容 uint32_t tick 回绕，并避免任务切换造成的
 *       微小“未来时间”被无符号下溢误报为 65535 ms。
 */
uint16_t Communication_ComputeSampleAgeMs(uint32_t now_ms,
                                          uint32_t sample_time_ms);
/** @brief 将 int32_t 饱和转换为协议使用的 int16_t。 */
int16_t Communication_ClampInt32ToI16(int32_t value);
/** @brief 按 scale 四舍五入浮点值，供遥测定点化且避免未定义强转截断。 */
int32_t Communication_RoundFloatToI32(float value, float scale);

/** @brief 判断帧 flags 是否要求发送 ACK。 */
bool Communication_FrameHasAckRequest(const ChassisProtocolFrameView *frame);
/** @brief 使用半范围规则把命令序号分类为新帧、重复帧或旧帧。 */
CommunicationCommandSequenceState Communication_ClassifyCommandSequence(
    uint8_t sequence);
/** @brief 记录已接受命令的本地时间和序列号，供超时/乱序诊断。 */
void Communication_RecordAcceptedCommand(uint32_t now_ms, uint8_t sequence);

/** @brief 编码并发送一帧底盘协议；发送缓冲区只在函数内部有效。 */
bool Communication_SendFrame(uint8_t type,
                             uint8_t flags,
                             const uint8_t *payload,
                             uint16_t payload_length);
/** @brief 回复已处理请求的 ACK 及可选 detail。 */
bool Communication_SendAck(uint8_t ref_type,
                           uint8_t ref_seq,
                           uint8_t status,
                           uint32_t detail);
/** @brief 回复拒绝/校验失败请求的 NACK 及错误 detail。 */
bool Communication_SendNack(uint8_t ref_type,
                            uint8_t ref_seq,
                            uint8_t status,
                            uint32_t detail);
/** @brief 发送 PARAM_VALUE，只有 VERIFY 读回或明确读取请求才调用。 */
bool Communication_SendParamValue(uint16_t param_id,
                                  uint8_t value_type,
                                  uint8_t flags,
                                  uint32_t value_raw);

/** @brief 发送电机控制目标、反馈、PID 和输出接受状态诊断。 */
bool Communication_SendMotorDiagnostic(uint32_t now_ms);

/** @brief 从 payload 指定偏移读取 1 字节并做边界检查。 */
bool Communication_ReadU8(const ChassisProtocolFrameView *frame,
                          size_t offset,
                          uint8_t *value);
/** @brief 从 payload 指定偏移读取小端 int16_t。 */
bool Communication_ReadI16(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           int16_t *value);
/** @brief 从 payload 指定偏移读取小端 uint16_t。 */
bool Communication_ReadU16(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint16_t *value);
/** @brief 从 payload 指定偏移读取小端 uint32_t。 */
bool Communication_ReadU32(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint32_t *value);
/** @brief 从 payload 指定偏移读取小端 uint64_t。 */
bool Communication_ReadU64(const ChassisProtocolFrameView *frame,
                           size_t offset,
                           uint64_t *value);

/** @brief 校验并应用命令超时参数，单位 ms。 */
bool Communication_SetCommandTimeout(uint32_t command_timeout_ms);
/** @brief 将内部最新命令发布到线程安全 mailbox。 */
void Communication_PublishCommand(void);
void Communication_SetPeriod(uint32_t *period_ms,
                             uint32_t *next_due_ms,
                             uint32_t now_ms,
                             uint32_t new_period_ms);

/** @brief 处理 PARAM_GET，必要时发送当前运行时参数值。 */
bool Communication_HandleParamGet(const ChassisProtocolEvent *event,
                                  uint32_t now_ms,
                                  uint8_t *response_status);
/** @brief 处理 PARAM_SET，执行范围校验并拒绝尚未实现的 SAVE。 */
bool Communication_HandleParamSet(const ChassisProtocolEvent *event,
                                  uint32_t now_ms,
                                  uint8_t *response_status);
/** @brief 校验命令新鲜度、模式和安全条件后更新 command mailbox。 */
bool Communication_HandleCommandFrame(const ChassisProtocolEvent *event,
                                      uint32_t now_ms);
/** @brief 在通信任务上下文分发解析事件，ISR 不直接执行业务。 */
void Communication_HandleProtocolEvent(const ChassisProtocolEvent *event,
                                       void *context);

/** @brief 发送底盘模式、故障和命令年龄等基础状态帧。 */
bool Communication_SendBaseState(uint32_t now_ms);
/** @brief 发送双轮速度、累计里程和编码器来源。 */
bool Communication_SendWheelOdom(uint32_t now_ms);
/** @brief 发送 IMU 最新快照的定点化姿态/惯性数据。 */
bool Communication_SendImu(uint32_t now_ms);
/** @brief 发送从左侧到右侧五路 ToF 样本及可用位。 */
bool Communication_SendTof(uint32_t now_ms);
/** @brief 发送升降杆请求、实际输出、TTL 和停机原因。 */
bool Communication_SendLiftState(uint32_t now_ms);
bool Communication_SendBattery(uint32_t now_ms);
/** @brief 按各路 deadline 批量发送到期遥测，随后推进下一截止时间。 */
void Communication_SendDueTelemetry(uint32_t now_ms);
/** @brief 计算距离下一路遥测 deadline 的等待毫秒数。 */
uint32_t Communication_NextTelemetryWaitMs(uint32_t now_ms);

/** @brief 通信任务主循环：等待 DMA 通知、解析协议并调度发送。 */
void Communication_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* COMMUNICATION_INTERNAL_H */
