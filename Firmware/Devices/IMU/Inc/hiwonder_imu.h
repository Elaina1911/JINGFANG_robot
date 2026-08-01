/**
 * @file hiwonder_imu.h
 * @brief Hiwonder 十轴 UART IMU 帧解析与物理量换算接口。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，描述本模块的接口、数据结构和实现边界。
 */
#ifndef HIWONDER_IMU_H
#define HIWONDER_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HIWONDER_IMU_REPORT_HEADER_FIRST   UINT8_C(0x55)
#define HIWONDER_IMU_REPORT_HEADER_SECOND  UINT8_C(0x55)
#define HIWONDER_IMU_CONFIG_HEADER_SECOND  UINT8_C(0xAF)
#define HIWONDER_IMU_MAX_PAYLOAD_LENGTH    UINT8_C(32)

#define HIWONDER_IMU_FRAME_MASK_ATTITUDE    UINT32_C(0x00000001)
#define HIWONDER_IMU_FRAME_MASK_QUATERNION  UINT32_C(0x00000002)
#define HIWONDER_IMU_FRAME_MASK_ACC_GYRO    UINT32_C(0x00000004)
#define HIWONDER_IMU_FRAME_MASK_MAG         UINT32_C(0x00000008)
#define HIWONDER_IMU_FRAME_MASK_BARO        UINT32_C(0x00000010)

typedef enum
{
  HIWONDER_IMU_FRAME_ATTITUDE = 0x01U,
  HIWONDER_IMU_FRAME_QUATERNION = 0x02U,
  HIWONDER_IMU_FRAME_ACC_GYRO = 0x03U,
  HIWONDER_IMU_FRAME_MAG = 0x04U,
  HIWONDER_IMU_FRAME_BARO = 0x05U
} HiwonderImuFrameId;

typedef enum
{
  HIWONDER_IMU_CMD_SAVE = 0x00U,
  HIWONDER_IMU_CMD_SENCAL = 0x01U,
  HIWONDER_IMU_CMD_SENSTA = 0x02U,
  HIWONDER_IMU_CMD_GYROFSR = 0x03U,
  HIWONDER_IMU_CMD_ACCFSR = 0x04U,
  HIWONDER_IMU_CMD_GYROBW = 0x05U,
  HIWONDER_IMU_CMD_ACCBW = 0x06U,
  HIWONDER_IMU_CMD_BAUD = 0x07U,
  HIWONDER_IMU_CMD_RETURNSET = 0x08U,
  HIWONDER_IMU_CMD_RETURNSET2 = 0x09U,
  HIWONDER_IMU_CMD_RETURNRATE = 0x0AU,
  HIWONDER_IMU_CMD_ALG = 0x0BU,
  HIWONDER_IMU_CMD_ASM = 0x0CU,
  HIWONDER_IMU_CMD_GAUCAL = 0x0DU,
  HIWONDER_IMU_CMD_BAUCAL = 0x0EU,
  HIWONDER_IMU_CMD_REPORTCTRL = 0x0FU,
  HIWONDER_IMU_CMD_RESET = 0x7FU
} HiwonderImuCommandId;

typedef enum
{
  HIWONDER_IMU_FRAME_TYPE_REPORT = 0U,
  HIWONDER_IMU_FRAME_TYPE_CONFIG = 1U
} HiwonderImuFrameType;

/** @brief 跨 DMA 环形缓冲区的 IMU 字节片段；只在本次解析回调期间有效。 */
typedef struct
{
  const uint8_t *data;
  size_t length;
} HiwonderImuByteSpan;

/**
 * @brief IMU 解析器所需的最小流接口。
 *
 * 实现通常直接适配 DMA circular ring；解析器只 peek/取双 span，成功后才
 * consume，因此可以覆盖半包、粘包和环回而不复制完整 payload。
 */
typedef struct
{
  /** 传给各流回调的底层上下文，例如 UART DMA ring 实例。 */
  void *context;
  size_t (*available)(void *context); /**< 返回尚未消费的字节数。 */
  bool (*peek)(void *context, size_t offset, uint8_t *value); /**< 查看偏移字节。 */
  /** 获取从 offset 开始的一个或两个零拷贝片段。 */
  bool (*get_spans)(void *context, size_t offset, size_t length,
                    HiwonderImuByteSpan spans[2], size_t *span_count);
  bool (*consume)(void *context, size_t length); /**< 成功解析后推进消费游标。 */
} HiwonderImuByteSource;

typedef struct
{
  /** 解析出的帧类型：主动上报或配置应答。 */
  HiwonderImuFrameType frame_type;
  /** 报告/配置命令 ID。 */
  uint8_t frame_id;
  /** DATA 区长度，单位 byte。 */
  uint8_t payload_length;
  /** DATA 区跨 DMA ring 的一个或两个只读片段。 */
  HiwonderImuByteSpan payload[2];
  /** payload 实际使用的片段数量，取 1 或 2。 */
  size_t payload_span_count;
} HiwonderImuFrameView;

typedef struct
{
  /** 帧发布序号；每解码一帧对应字段后递增。 */
  uint32_t sequence;
  /** 最近一次字段更新的本地时间，单位 ms。 */
  uint32_t sample_time_ms;
  /** 已收到过的报告类型位图，允许上层判断字段是否新鲜。 */
  uint32_t frame_mask;
  /** 欧拉滚转角，单位 degree。 */
  float roll_deg;
  /** 欧拉俯仰角，单位 degree。 */
  float pitch_deg;
  /** 欧拉偏航角，单位 degree。 */
  float yaw_deg;
  /** 四元数标量分量。 */
  float q0;
  /** 四元数 X 分量。 */
  float q1;
  /** 四元数 Y 分量。 */
  float q2;
  /** 四元数 Z 分量。 */
  float q3;
  /** 三轴加速度，单位 g。 */
  float ax_g;
  /** 三轴加速度，单位 g。 */
  float ay_g;
  /** 三轴加速度，单位 g。 */
  float az_g;
  /** 三轴角速度，单位 degree/s。 */
  float gx_dps;
  /** 三轴角速度，单位 degree/s。 */
  float gy_dps;
  /** 三轴角速度，单位 degree/s。 */
  float gz_dps;
  /** 陀螺仪温度，单位摄氏度。 */
  float gyro_temperature_c;
  /** 三轴磁力计原始量化值。 */
  int16_t mx_raw;
  /** 三轴磁力计原始量化值。 */
  int16_t my_raw;
  /** 三轴磁力计原始量化值。 */
  int16_t mz_raw;
  /** 气压，单位 Pa。 */
  int32_t pressure_pa;
  /** 气压，单位 hPa。 */
  float pressure_hpa;
  /** 相对高度，单位 cm。 */
  int32_t altitude_cm;
  /** 相对高度，单位 m。 */
  float altitude_m;
  /** 气压计温度，单位摄氏度。 */
  float baro_temperature_c;
} HiwonderImuSnapshot;

typedef struct
{
  /** 已通过校验的有效帧总数。 */
  uint32_t valid_frames;
  /** 其中属于主动上报的帧数。 */
  uint32_t report_frames;
  /** 其中属于配置应答的帧数。 */
  uint32_t config_frames;
  /** 长度字段不合法的累计次数。 */
  uint32_t length_errors;
  /** checksum 不匹配的累计次数。 */
  uint32_t checksum_errors;
  /** 超过最大 payload 长度的帧数。 */
  uint32_t oversize_frames;
  /** ID 未知但帧格式完整的帧数。 */
  uint32_t unknown_frames;
  /** 为重新同步而丢弃的前导字节数。 */
  uint32_t discarded_bytes;
} HiwonderImuParserStats;

typedef struct
{
  /** 解析过程中累计的错误和成功统计。 */
  HiwonderImuParserStats stats;
  /** 当前 ACC 帧量程配置编码。 */
  uint8_t acc_range_code;
  /** 当前陀螺仪量程配置编码。 */
  uint8_t gyro_range_code;
  /** 本解析器允许接受的最大 payload 长度，单位 byte。 */
  uint16_t max_payload_length;
} HiwonderImuParser;

typedef void (*HiwonderImuFrameCallback)(const HiwonderImuFrameView *frame,
                                         void *context);

/**
 * @brief 计算 IMU 帧校验和。
 * @param data   参与累加的数据。
 * @param length 数据长度。
 * @return 低 8 位校验和。
 */
uint8_t HiwonderImu_Checksum(const uint8_t *data, size_t length);

/**
 * @brief 组装一帧配置命令。
 * @param command_id 配置命令编号。
 * @param data       数据区。
 * @param data_length 数据区长度。
 * @param read_command 是否为读命令。
 * @param out        输出缓冲区。
 * @param out_capacity 输出缓冲区大小。
 * @param out_length  实际输出长度。
 * @retval true 成功。
 */
bool HiwonderImu_BuildConfigFrame(uint8_t command_id,
                                  const uint8_t *data,
                                  size_t data_length,
                                  bool read_command,
                                  uint8_t *out,
                                  size_t out_capacity,
                                  size_t *out_length);

/**
 * @brief 初始化 IMU 协议解析器。
 * @param parser 解析器对象。
 */
void HiwonderImuParser_Init(HiwonderImuParser *parser);

/**
 * @brief 设置加速度与陀螺仪量程编码，用于缩放 ACC/GYRO 帧。
 * @param parser 解析器对象。
 * @param acc_range_code 加速度量程编码。
 * @param gyro_range_code 陀螺仪量程编码。
 */
void HiwonderImuParser_SetRangeCodes(HiwonderImuParser *parser,
                                     uint8_t acc_range_code,
                                     uint8_t gyro_range_code);

/** @brief 获取半包、超长、校验失败和有效帧统计。 */
HiwonderImuParserStats HiwonderImuParser_GetStats(
    const HiwonderImuParser *parser);

/**
 * @brief 从字节流中尽可能解析 IMU 帧。
 * @param parser 解析器对象。
 * @param source 字节流源。
 * @param callback 解析到有效帧时的回调。
 * @param context 回调上下文。
 * @return 成功处理的有效帧数量。
 */
size_t HiwonderImuParser_Process(HiwonderImuParser *parser,
                                 HiwonderImuByteSource *source,
                                 HiwonderImuFrameCallback callback,
                                 void *context);

/**
 * @brief 将报告帧 DATA 区解码到快照中。
 * @param parser 解析器对象。
 * @param frame 报告帧视图。
 * @param snapshot 输出快照。
 * @retval true 成功。
 */
bool HiwonderImu_DecodeReportFrame(const HiwonderImuParser *parser,
                                   const HiwonderImuFrameView *frame,
                                   HiwonderImuSnapshot *snapshot);

/** @brief 将整数波特率（含 921600 和 115200）映射为配置码。 */
bool HiwonderImu_EncodeBaudRate(uint32_t baudrate, uint8_t *code);
/** @brief 将配置码解码为整数波特率。 */
bool HiwonderImu_DecodeBaudRate(uint8_t code, uint32_t *baudrate);
/** @brief 将主动上报频率（最高 250 Hz）映射为配置码。 */
bool HiwonderImu_EncodeReturnRate(uint32_t hertz, uint8_t *code);
/** @brief 将配置码解码为主动上报频率。 */
bool HiwonderImu_DecodeReturnRate(uint8_t code, uint32_t *hertz);

#ifdef __cplusplus
}
#endif

#endif /* HIWONDER_IMU_H */
