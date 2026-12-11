/** @brief 主控制任务独占的自动充电通路状态机。 */
#ifndef CHARGE_CONTROL_H
#define CHARGE_CONTROL_H
#include <stdbool.h>
#include <stdint.h>

#define CHARGE_STATUS_INITIALIZED     UINT16_C(0x0001)
#define CHARGE_STATUS_ENABLED         UINT16_C(0x0002)
#define CHARGE_STATUS_QUALIFYING      UINT16_C(0x0004)
#define CHARGE_STATUS_NO_INPUT        UINT16_C(0x0008)
#define CHARGE_STATUS_SAMPLE_INVALID  UINT16_C(0x0010)
#define CHARGE_STATUS_MOTION_REQUEST  UINT16_C(0x0020)
#define CHARGE_STATUS_NOT_STANDBY     UINT16_C(0x0040)
#define CHARGE_STATUS_GPIO_ERROR      UINT16_C(0x0080)
#define CHARGE_STATUS_WHEELS_MOVING   UINT16_C(0x0100)
#define CHARGE_STATUS_LIFT_ACTIVE     UINT16_C(0x0200)
#define CHARGE_STATUS_CONTROL_STALE   UINT16_C(0x0400)
#define CHARGE_STATUS_OFF_SETTLING    UINT16_C(0x0800)
#define CHARGE_STATUS_VOLTAGE_STOP    UINT16_C(0x1000) /**< 电压达标停充锁存，非电流确认充满。 */
#define CHARGE_STATUS_VOLTAGE_CONFIRM UINT16_C(0x2000)

typedef struct {
  uint32_t qualify_ms;
  uint32_t update_timeout_ms;
  uint32_t off_settle_ms;
  uint16_t voltage_stop_mv;
  uint32_t voltage_confirm_ms;
  uint32_t input_removal_reset_ms;
  uint32_t measure_interval_ms;
  uint32_t measure_timeout_ms;
  uint32_t voltage_sample_timeout_ms;
} ChargeControlConfig;

typedef struct {
  bool samples_valid;
  bool input_present;
  bool standby;
  bool command_idle;
  bool wheels_stopped;
  bool lift_idle;
  uint16_t battery_voltage_mv; /**< 合格断充批次，必须同时检查时间与开关代号。 */
  bool input_removed; /**< 最近有效单次输入电压已降到释放门限。 */
  bool voltage_valid;
  uint32_t voltage_time_ms;
  uint32_t voltage_token;
} ChargeControlInput;

/** @brief 初始化先拉低 PG6；配置或 GPIO 校验失败返回 false。 */
bool ChargeControl_Init(const ChargeControlConfig *config, uint32_t now_ms);
/** @brief 必须在写电机/升降输出之前调用；任一条件失败本周期立即撤销使能。 */
void ChargeControl_Update(const ChargeControlInput *input, uint32_t now_ms);
/** @brief 原子读取软件控制状态；ENABLED 不代表已经测到充电电流。 */
uint16_t ChargeControl_GetStatus(uint32_t now_ms);
/** @brief PG6 已关、RC 等待结束且无驱动故障后才允许运动输出。 */
bool ChargeControl_IsMotionReady(uint32_t now_ms);
/** @brief 单原子开关代号；bit0=1 时不允许电量采样（含未初始化/故障/维护过期）。 */
uint32_t ChargeControl_GetSamplingToken(uint32_t now_ms);
#endif
