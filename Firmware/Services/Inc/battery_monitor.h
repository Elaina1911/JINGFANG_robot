/** @brief HAL/RTOS 无关的电压滤波、3S 电量估算和告警判定。 */
#ifndef BATTERY_MONITOR_H
#define BATTERY_MONITOR_H
#include <stdbool.h>
#include <stdint.h>

#define BATTERY_CHANNEL_COUNT 2U
#define BATTERY_CHANNEL_PACK 0U
#define BATTERY_CHANNEL_CHARGE 1U
#define BATTERY_BATCH_COUNT 32U
#define BATTERY_FLAG_LOW             UINT8_C(0x01)
#define BATTERY_FLAG_CRITICAL        UINT8_C(0x02)
#define BATTERY_FLAG_CHARGE_ENABLED  UINT8_C(0x04) /**< PG6 充电通路使能，非电流确认。 */
#define BATTERY_FLAG_ONLINE          UINT8_C(0x08)
#define BATTERY_FLAG_INPUT_PRESENT   UINT8_C(0x20)
#define BATTERY_FLAG_SAMPLE_FAULT    UINT8_C(0x40)
#define BATTERY_FLAG_SOC_ESTIMATED   UINT8_C(0x80)

typedef struct {
  uint16_t reference_mv;
  uint16_t low_mv;
  uint16_t critical_mv;
  uint16_t recovery_mv;
  uint16_t charge_present_mv;
  uint16_t charge_release_mv;
  uint8_t alarm_confirm_batches;
  uint32_t off_settle_ms; /**< 最短断充静置时间。 */
  uint16_t stable_delta_mv; /**< 相邻批次均值差；0 仅用于独立原始换算测试。 */
  uint16_t stable_spread_mv; /**< 批内全极差门限，0 不检查。 */
  uint32_t report_timeout_ms; /**< 断充缓存有效期，0 不单独限制缓存。 */
} BatteryConfig;

typedef struct {
  uint32_t raw[BATTERY_CHANNEL_COUNT];
  uint8_t valid_mask; /**< 每路 HAL 读取成功位，电压有效性另行判断。 */
  uint32_t sampling_token; /**< MOS 代号；bit0=1 时禁止用于电量，代号变化丢弃半批。 */
} BatteryRawSample;

typedef struct {
  uint32_t sample_time_ms[BATTERY_CHANNEL_COUNT]; /**< 连续原始诊断批次时间，不能当成电量时间。 */
  uint32_t latest_sample_time_ms[BATTERY_CHANNEL_COUNT]; /**< 最近单次有效 ADC 时间。 */
  uint16_t latest_voltage_mv[BATTERY_CHANNEL_COUNT]; /**< 最近单次换算电压，用于快速关断。 */
  uint32_t error_count[BATTERY_CHANNEL_COUNT];
  uint16_t voltage_mv[BATTERY_CHANNEL_COUNT]; /**< PACK=断充电量缓存（无输入可用负载下均值）；CHARGE=连续输入均值。 */
  uint16_t raw[BATTERY_CHANNEL_COUNT];
  uint16_t spread[BATTERY_CHANNEL_COUNT];
  uint16_t soc_x10; /**< UINT16_MAX=未知；有效时为 3S 电压估算。 */
  uint8_t valid_mask; /**< 连续原始 ADC 健康位；电量另需 soc_x10 非未知。 */
  uint8_t flags;
  uint32_t rest_time_ms; /**< 最近有效断充电量批次时间；充电期间不刷新。 */
  uint32_t rest_token;
  bool rest_valid; /**< 当前电量批次满足严格充电稳定门限；不等同于遥测 ONLINE。 */
} BatterySnapshot;

typedef struct {
  uint32_t sum;
  uint32_t minimum;
  uint32_t maximum;
  uint8_t count;
} BatteryFilter;

typedef struct {
  BatteryConfig config;
  BatteryFilter filter[BATTERY_CHANNEL_COUNT];
  BatterySnapshot snapshot;
  uint8_t low_count;
  uint8_t critical_count;
  BatteryFilter rest_filter;
  uint32_t sampling_token;
  uint32_t rest_start_ms;
  uint16_t candidate_mv;
  bool token_seen;
  bool candidate_valid;
} BatteryMonitor;

bool BatteryMonitor_Init(BatteryMonitor *monitor, const BatteryConfig *config);
void BatteryMonitor_Update(BatteryMonitor *monitor,
                           const BatteryRawSample *sample, uint32_t now_ms);
/** @brief 清除过期数据的有效位；不改写历史电压和原始采样时间。 */
void BatterySnapshot_Expire(BatterySnapshot *snapshot, uint32_t now_ms,
                            uint32_t timeout_ms);
#endif
