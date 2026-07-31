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
  void *context;
  size_t (*available)(void *context); /**< 返回尚未消费的字节数。 */
  bool (*peek)(void *context, size_t offset, uint8_t *value); /**< 查看偏移字节。 */
  bool (*get_spans)(void *context, size_t offset, size_t length,
                    HiwonderImuByteSpan spans[2], size_t *span_count);
  bool (*consume)(void *context, size_t length); /**< 成功解析后推进消费游标。 */
} HiwonderImuByteSource;

typedef struct
{
  HiwonderImuFrameType frame_type;
  uint8_t frame_id;
  uint8_t payload_length;
  HiwonderImuByteSpan payload[2];
  size_t payload_span_count;
} HiwonderImuFrameView;

typedef struct
{
  uint32_t sequence;
  uint32_t sample_time_ms;
  uint32_t frame_mask;
  float roll_deg;
  float pitch_deg;
  float yaw_deg;
  float q0;
  float q1;
  float q2;
  float q3;
  float ax_g;
  float ay_g;
  float az_g;
  float gx_dps;
  float gy_dps;
  float gz_dps;
  float gyro_temperature_c;
  int16_t mx_raw;
  int16_t my_raw;
  int16_t mz_raw;
  int32_t pressure_pa;
  float pressure_hpa;
  int32_t altitude_cm;
  float altitude_m;
  float baro_temperature_c;
} HiwonderImuSnapshot;

typedef struct
{
  uint32_t valid_frames;
  uint32_t report_frames;
  uint32_t config_frames;
  uint32_t length_errors;
  uint32_t checksum_errors;
  uint32_t oversize_frames;
  uint32_t unknown_frames;
  uint32_t discarded_bytes;
} HiwonderImuParserStats;

typedef struct
{
  HiwonderImuParserStats stats;
  uint8_t acc_range_code;
  uint8_t gyro_range_code;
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
