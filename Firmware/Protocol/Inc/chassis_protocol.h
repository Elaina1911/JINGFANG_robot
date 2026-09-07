/**
 * @file chassis_protocol.h
 * @brief 上位机/下位机底盘协议 v2 的帧常量、事件和零拷贝接口。
 *
 * 帧为 `AA 55 VER TYPE SEQ FLAGS LEN_LE PAYLOAD CRC_LE`，CRC16-Modbus 覆盖
 * VER 至 PAYLOAD。协议只传控制、状态、轮式里程计、IMU、ToF、电池和故障事件，
 * 不包含图像分片业务。
 */
#ifndef CHASSIS_PROTOCOL_H
#define CHASSIS_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol_byte_stream.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_PROTOCOL_HEADER_FIRST         UINT8_C(0xAA)
#define CHASSIS_PROTOCOL_HEADER_SECOND        UINT8_C(0x55)
#define CHASSIS_PROTOCOL_VERSION              UINT8_C(0x02)
#define CHASSIS_PROTOCOL_PAYLOAD_OFFSET       UINT16_C(8)
#define CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH   UINT16_C(64)
#define CHASSIS_PROTOCOL_FRAME_OVERHEAD       UINT16_C(10)
#define CHASSIS_PROTOCOL_MAX_FRAME_LENGTH     \
  (CHASSIS_PROTOCOL_FRAME_OVERHEAD + CHASSIS_PROTOCOL_MAX_PAYLOAD_LENGTH)
#define CHASSIS_PROTOCOL_MANUAL_CONTROL_PAYLOAD_LENGTH UINT16_C(12)
#define CHASSIS_PROTOCOL_MANUAL_AXIS_LIMIT             INT16_C(1000)
#define CHASSIS_PROTOCOL_MANUAL_GEAR_DIRECT             UINT8_C(0)
#define CHASSIS_PROTOCOL_MANUAL_GEAR_LOW                UINT8_C(1)
#define CHASSIS_PROTOCOL_MANUAL_GEAR_MEDIUM             UINT8_C(2)
#define CHASSIS_PROTOCOL_MANUAL_GEAR_HIGH               UINT8_C(3)
#define CHASSIS_PROTOCOL_MANUAL_GEAR_MAX                \
  CHASSIS_PROTOCOL_MANUAL_GEAR_HIGH
#define CHASSIS_PROTOCOL_LIFT_CONTROL_PAYLOAD_LENGTH   UINT16_C(4)
#define CHASSIS_PROTOCOL_TELEM_LIFT_PAYLOAD_LENGTH     UINT16_C(12)
#define CHASSIS_PROTOCOL_TELEM_MOTOR_DIAG_PAYLOAD_LENGTH UINT16_C(32)
#define CHASSIS_PROTOCOL_TELEM_TOF_SENSOR_COUNT UINT8_C(5)
#define CHASSIS_PROTOCOL_TELEM_TOF_PAYLOAD_LENGTH UINT16_C(26)
#define CHASSIS_PROTOCOL_TELEM_TOF_STAMP_OFFSET UINT16_C(0)
#define CHASSIS_PROTOCOL_TELEM_TOF_DISTANCE_OFFSET UINT16_C(4)
#define CHASSIS_PROTOCOL_TELEM_TOF_STATUS_OFFSET UINT16_C(14)
#define CHASSIS_PROTOCOL_TELEM_TOF_VALID_MASK_OFFSET UINT16_C(19)
#define CHASSIS_PROTOCOL_TELEM_TOF_BLOCKED_MASK_OFFSET UINT16_C(20)
#define CHASSIS_PROTOCOL_TELEM_TOF_UNAVAILABLE_MASK_OFFSET UINT16_C(21)
#define CHASSIS_PROTOCOL_TELEM_TOF_HEALTH_MASK_OFFSET UINT16_C(22)
#define CHASSIS_PROTOCOL_TELEM_TOF_FLAGS_OFFSET UINT16_C(23)
#define CHASSIS_PROTOCOL_TELEM_TOF_RESERVED_OFFSET UINT16_C(24)

/** @brief TELEM_TOF 五个槽位的线序顺序和位图 bit 位置。 */
typedef enum
{
  CHASSIS_PROTOCOL_TOF_SLOT_LEFT_SIDE = 0,
  CHASSIS_PROTOCOL_TOF_SLOT_LEFT_FRONT,
  CHASSIS_PROTOCOL_TOF_SLOT_FRONT_CENTER,
  CHASSIS_PROTOCOL_TOF_SLOT_RIGHT_FRONT,
  CHASSIS_PROTOCOL_TOF_SLOT_RIGHT_SIDE,
  CHASSIS_PROTOCOL_TOF_SLOT_COUNT
} ChassisProtocolTofSlot;

#define CHASSIS_PROTOCOL_FLAG_ACK_REQ         UINT8_C(0x01)
#define CHASSIS_PROTOCOL_FLAG_RESPONSE        UINT8_C(0x02)
#define CHASSIS_PROTOCOL_FLAG_URGENT          UINT8_C(0x04)
#define CHASSIS_PROTOCOL_FLAG_VOLATILE        UINT8_C(0x08)

typedef enum
{
  CHASSIS_PROTOCOL_CMD_CHASSIS_TWIST = 0x10U,
  CHASSIS_PROTOCOL_CMD_MODE = 0x11U,
  CHASSIS_PROTOCOL_CMD_PARAM_SET = 0x12U,
  CHASSIS_PROTOCOL_CMD_PARAM_GET = 0x13U,
  CHASSIS_PROTOCOL_CMD_TIME_SYNC = 0x14U,
  CHASSIS_PROTOCOL_CMD_MANUAL_CONTROL = 0x15U,
  CHASSIS_PROTOCOL_CMD_LIFT_CONTROL = 0x16U,
  CHASSIS_PROTOCOL_CMD_ESTOP = 0x1FU,
  CHASSIS_PROTOCOL_TELEM_BASE_STATE = 0x80U,
  CHASSIS_PROTOCOL_TELEM_WHEEL_ODOM = 0x81U,
  CHASSIS_PROTOCOL_TELEM_IMU = 0x82U,
  CHASSIS_PROTOCOL_TELEM_TOF = 0x83U,
  CHASSIS_PROTOCOL_TELEM_BATTERY = 0x84U,
  CHASSIS_PROTOCOL_EVENT_FAULT = 0x85U,
  CHASSIS_PROTOCOL_ACK = 0x86U,
  CHASSIS_PROTOCOL_NACK = 0x87U,
  CHASSIS_PROTOCOL_PARAM_VALUE = 0x88U,
  CHASSIS_PROTOCOL_TELEM_LIFT_STATE = 0x89U,
  CHASSIS_PROTOCOL_TELEM_MOTOR_DIAG = 0x8AU
} ChassisProtocolType;

/** @brief CMD_MANUAL_CONTROL 的方向键位；可组合形成斜向手动动作。 */
#define CHASSIS_PROTOCOL_MANUAL_BUTTON_FORWARD UINT8_C(0x01)
#define CHASSIS_PROTOCOL_MANUAL_BUTTON_REVERSE UINT8_C(0x02)
#define CHASSIS_PROTOCOL_MANUAL_BUTTON_LEFT    UINT8_C(0x04)
#define CHASSIS_PROTOCOL_MANUAL_BUTTON_RIGHT   UINT8_C(0x08)
#define CHASSIS_PROTOCOL_MANUAL_BUTTON_MASK    UINT8_C(0x0F)

typedef enum
{
  CHASSIS_PROTOCOL_STATUS_OK = 0U,
  CHASSIS_PROTOCOL_STATUS_BAD_LENGTH = 1U,
  CHASSIS_PROTOCOL_STATUS_BAD_RANGE = 2U,
  CHASSIS_PROTOCOL_STATUS_BAD_STATE = 3U,
  CHASSIS_PROTOCOL_STATUS_BUSY = 4U,
  CHASSIS_PROTOCOL_STATUS_DENIED = 5U,
  CHASSIS_PROTOCOL_STATUS_UNKNOWN_TYPE = 6U,
  CHASSIS_PROTOCOL_STATUS_INTERNAL = 7U
} ChassisProtocolStatus;

typedef struct
{
  /** VER/TYPE/SEQ/FLAGS/LEN 字段的解码结果。 */
  uint8_t version;
  uint8_t type;
  uint8_t sequence;
  uint8_t flags;
  uint16_t payload_length;
  /** 已知类型的固定长度；未知类型为 0。 */
  uint16_t expected_payload_length;
  /** TYPE 是否在当前协议描述表中注册。 */
  bool known_type;
  /** payload 的一个或两个 DMA 直接引用。 */
  ProtocolByteSpan payload[2];
  size_t payload_span_count;
} ChassisProtocolFrameView;

typedef enum
{
  CHASSIS_PROTOCOL_EVENT_FRAME = 0,
  CHASSIS_PROTOCOL_EVENT_VERSION_ERROR,
  CHASSIS_PROTOCOL_EVENT_LENGTH_ERROR,
  CHASSIS_PROTOCOL_EVENT_CRC_ERROR
} ChassisProtocolEventType;

typedef struct
{
  /** 完整帧、版本错、长度错或 CRC 错事件。 */
  ChassisProtocolEventType type;
  ChassisProtocolFrameView frame;
  uint16_t received_crc;
  uint16_t calculated_crc;
} ChassisProtocolEvent;

typedef struct
{
  /** 解析成功和各类错误累计次数。 */
  uint32_t valid_frames;
  uint32_t length_errors;
  uint32_t crc_errors;
  uint32_t version_errors;
  uint32_t discarded_bytes;
} ChassisProtocolParserStats;

typedef struct
{
  /** 解析器允许的最大 payload 长度。 */
  uint16_t max_payload_length;
  ChassisProtocolParserStats stats;
} ChassisProtocolParser;

/** @brief 解析器同步发布事件的回调；payload 指针只在回调期间有效。 */
typedef void (*ChassisProtocolEventCallback)(const ChassisProtocolEvent *event,
                                             void *context);

/** @brief 初始化解析器和统计。 */
bool ChassisProtocolParser_Init(ChassisProtocolParser *parser,
                                uint16_t max_payload_length);
/** @brief 扫描 DMA 流并处理当前完整帧/错误事件。 */
size_t ChassisProtocolParser_Process(ChassisProtocolParser *parser,
                                     ProtocolStreamSource *source,
                                     ChassisProtocolEventCallback callback,
                                     void *callback_context);
/** @brief 读取解析统计快照。 */
ChassisProtocolParserStats ChassisProtocolParser_GetStats(
    const ChassisProtocolParser *parser);

/** @brief 判断 TYPE 是否为上位机命令。 */
bool ChassisProtocol_IsCommandType(uint8_t type);

/** @brief 从跨环 payload 读取 U8。 */
bool ChassisProtocol_ReadU8(const ProtocolByteSpan spans[2],
                            size_t span_count,
                            size_t offset,
                            uint8_t *value);
/** @brief 从跨环 payload 读取小端 U16。 */
bool ChassisProtocol_ReadU16Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               uint16_t *value);
/** @brief 从跨环 payload 读取小端 I16。 */
bool ChassisProtocol_ReadI16Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               int16_t *value);
/** @brief 从跨环 payload 读取小端 U32。 */
bool ChassisProtocol_ReadU32Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               uint32_t *value);
/** @brief 从跨环 payload 读取小端 U64。 */
bool ChassisProtocol_ReadU64Le(const ProtocolByteSpan spans[2],
                               size_t span_count,
                               size_t offset,
                               uint64_t *value);

/** @brief 校验类型长度、编码协议帧并追加 CRC16-Modbus。 */
bool ChassisProtocol_EncodeFrame(uint8_t version,
                                 uint8_t type,
                                 uint8_t sequence,
                                 uint8_t flags,
                                 const uint8_t *payload,
                                 uint16_t payload_length,
                                 uint8_t *output,
                                 size_t capacity,
                                 size_t *output_length);

#ifdef __cplusplus
}
#endif

#endif /* CHASSIS_PROTOCOL_H */
