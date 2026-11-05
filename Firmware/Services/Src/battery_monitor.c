#include "battery_monitor.h"
#include <stddef.h>
#include <string.h>

/** @brief 3S 普通锂电的初始电压曲线；非库仑计，不作为充满或保护依据。 */
static uint16_t BatteryMonitor_EstimateSoc(uint16_t voltage)
{
  static const uint16_t mv[] = {9000, 9900, 10500, 10800, 11100,
                               11400, 11700, 12000, 12300, 12600};
  static const uint16_t soc[] = {0, 50, 100, 200, 350, 550, 700, 800, 900, 1000};
  if (voltage <= mv[0]) { return 0U; }
  for (uint32_t i = 1U; i < sizeof(mv) / sizeof(mv[0]); ++i)
  {
    if (voltage <= mv[i])
    {
      return (uint16_t)(soc[i - 1U] +
          (uint32_t)(voltage - mv[i - 1U]) * (soc[i] - soc[i - 1U]) /
          (mv[i] - mv[i - 1U]));
    }
  }
  return 1000U;
}

bool BatteryMonitor_Init(BatteryMonitor *m, const BatteryConfig *config)
{
  if ((m == NULL) || (config == NULL) ||
      (config->reference_mv < 2500U) || (config->reference_mv > 3600U) ||
      (config->critical_mv == 0U) || (config->low_mv <= config->critical_mv) ||
      (config->recovery_mv == 0U) ||
      ((uint32_t)config->low_mv + config->recovery_mv >= 12600U) ||
      (config->charge_present_mv <= config->charge_release_mv) ||
      (config->alarm_confirm_batches == 0U))
  { return false; }
  memset(m, 0, sizeof(*m));
  m->config = *config;
  m->snapshot.soc_x10 = UINT16_MAX;
  m->snapshot.flags = BATTERY_FLAG_SAMPLE_FAULT;
  return true;
}

static void BatteryMonitor_Alarm(bool low, bool released, uint8_t flag,
                                 uint8_t required, uint8_t *count, uint8_t *flags)
{
  if (released) { *flags &= (uint8_t)~flag; *count = 0U; }
  else if (low)
  {
    if (*count < required) { ++*count; }
    if (*count >= required) { *flags |= flag; }
  }
  else { *count = 0U; }
}

void BatteryMonitor_Update(BatteryMonitor *m,
                           const BatteryRawSample *sample, uint32_t now_ms)
{
  if ((m == NULL) || (sample == NULL)) { return; }
  for (uint32_t i = 0U; i < BATTERY_CHANNEL_COUNT; ++i)
  {
    const uint32_t full_scale = (i == BATTERY_CHANNEL_PACK) ? 65535U : 4095U;
    const uint32_t high_kohm = (i == BATTERY_CHANNEL_PACK) ? 100U : 150U;
    const uint8_t mask = (uint8_t)(1U << i);
    const uint32_t raw = sample->raw[i];
    const uint64_t denominator = (uint64_t)full_scale * 33U;
    BatteryFilter *f = &m->filter[i];
    /* 充电输入 0V 合法；电池 0V 与任一路接近满量程均不能伪装为有效。 */
    if (((sample->valid_mask & mask) == 0U) || (raw >= full_scale - 1U) ||
        ((i == BATTERY_CHANNEL_PACK) && (raw == 0U)))
    {
      memset(f, 0, sizeof(*f));
      m->snapshot.valid_mask &= (uint8_t)~mask;
      if (m->snapshot.error_count[i] != UINT32_MAX)
      { ++m->snapshot.error_count[i]; }
      if (i == BATTERY_CHANNEL_PACK)
      {
        m->snapshot.soc_x10 = UINT16_MAX;
        m->low_count = m->critical_count = 0U;
      }
      continue;
    }
    m->snapshot.latest_sample_time_ms[i] = now_ms;
    const uint32_t instantaneous_mv = (uint32_t)(((uint64_t)raw * m->config.reference_mv *
        (high_kohm + 33U) + denominator / 2U) / denominator);
    m->snapshot.latest_voltage_mv[i] = (uint16_t)instantaneous_mv;
    /* 拔掉充电输入时按单次采样撤销，不等待 32 点批次或慢速 IIR。 */
    if ((i == BATTERY_CHANNEL_CHARGE) &&
        (instantaneous_mv <= m->config.charge_release_mv))
    { m->snapshot.flags &= (uint8_t)~BATTERY_FLAG_INPUT_PRESENT; }
    if (f->count == 0U) { f->minimum = raw; f->maximum = raw; }
    if (raw < f->minimum) { f->minimum = raw; }
    if (raw > f->maximum) { f->maximum = raw; }
    f->sum += raw;
    ++f->count;
    if (f->count == BATTERY_BATCH_COUNT)
    {
      const uint32_t mean = (f->sum - f->minimum - f->maximum + 15U) / 30U;
      const uint32_t mv = (uint32_t)(((uint64_t)mean * m->config.reference_mv *
          (high_kohm + 33U) + (uint64_t)full_scale * 33U / 2U) /
          ((uint64_t)full_scale * 33U));
      if (!f->filter_ready) { f->filtered_q8 = (int32_t)(mv * 256U); }
      else { f->filtered_q8 += ((int32_t)(mv * 256U) - f->filtered_q8) / 8; }
      f->filter_ready = true;
      m->snapshot.voltage_mv[i] = (uint16_t)((f->filtered_q8 + 128) / 256);
      m->snapshot.raw[i] = (uint16_t)mean;
      m->snapshot.spread[i] = (uint16_t)(f->maximum - f->minimum);
      m->snapshot.sample_time_ms[i] = now_ms;
      m->snapshot.valid_mask |= mask;
      f->count = 0U;
      f->sum = 0U;
      if (i == BATTERY_CHANNEL_PACK)
      {
        m->snapshot.soc_x10 = BatteryMonitor_EstimateSoc(m->snapshot.voltage_mv[i]);
        /* 告警看本批电压，避免慢速显示 IIR 延迟欠压诊断。 */
        BatteryMonitor_Alarm(mv <= m->config.low_mv,
            mv >= (uint32_t)m->config.low_mv + m->config.recovery_mv,
            BATTERY_FLAG_LOW, m->config.alarm_confirm_batches,
            &m->low_count, &m->snapshot.flags);
        BatteryMonitor_Alarm(mv <= m->config.critical_mv,
            mv >= (uint32_t)m->config.critical_mv + m->config.recovery_mv,
            BATTERY_FLAG_CRITICAL, m->config.alarm_confirm_batches,
            &m->critical_count, &m->snapshot.flags);
      }
      else
      {
        if ((mv >= m->config.charge_present_mv) &&
            (instantaneous_mv > m->config.charge_release_mv))
        { m->snapshot.flags |= BATTERY_FLAG_INPUT_PRESENT; }
        else if (mv <= m->config.charge_release_mv)
        { m->snapshot.flags &= (uint8_t)~BATTERY_FLAG_INPUT_PRESENT; }
      }
    }
  }
  BatterySnapshot_Expire(&m->snapshot, now_ms, UINT32_MAX);
}

void BatterySnapshot_Expire(BatterySnapshot *s, uint32_t now_ms, uint32_t timeout_ms)
{
  if (s == NULL) { return; }
  for (uint32_t i = 0U; i < BATTERY_CHANNEL_COUNT; ++i)
  {
    /* 读快照前采下的 now 可能略早于生产者时间，负的微小年龄按 0 处理。 */
    const int32_t age = (int32_t)(now_ms - s->sample_time_ms[i]);
    if ((age >= 0) && ((uint32_t)age >= timeout_ms))
    { s->valid_mask &= (uint8_t)~(1U << i); }
  }
  s->flags &= (uint8_t)~(BATTERY_FLAG_ONLINE | BATTERY_FLAG_SOC_ESTIMATED |
                          BATTERY_FLAG_SAMPLE_FAULT);
  if ((s->valid_mask & 1U) != 0U)
  { s->flags |= BATTERY_FLAG_ONLINE | BATTERY_FLAG_SOC_ESTIMATED; }
  else { s->soc_x10 = UINT16_MAX; }
  if ((s->valid_mask & 2U) == 0U)
  { s->flags &= (uint8_t)~BATTERY_FLAG_INPUT_PRESENT; }
  if (s->valid_mask != 3U) { s->flags |= BATTERY_FLAG_SAMPLE_FAULT; }
}
