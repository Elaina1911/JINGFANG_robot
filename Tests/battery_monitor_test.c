#include <assert.h>
#include <stdio.h>
#include "battery_monitor.h"

static BatteryConfig config = {3300, 10800, 10200, 300, 11500, 11000, 3};

static uint32_t Raw(uint32_t mv, uint32_t channel)
{
  return (uint32_t)(((uint64_t)mv * 33U * (channel ? 4095U : 65535U)) /
                    (3300U * (channel ? 183U : 133U)));
}

static void Batch(BatteryMonitor *m, uint32_t bat, uint32_t chg, uint32_t now)
{
  BatteryRawSample s = {.raw = {Raw(bat, 0), Raw(chg, 1)}, .valid_mask = 3U};
  for (unsigned i = 0; i < 32; ++i)
  { BatteryMonitor_Update(m, &s, now); }
}

int main(void)
{
  BatteryMonitor m;
  BatterySnapshot s;
  assert(!BatteryMonitor_Init(NULL, &config));
  BatteryConfig bad = config;
  bad.critical_mv = bad.low_mv;
  assert(!BatteryMonitor_Init(&m, &bad));
  assert(BatteryMonitor_Init(&m, &config));
  assert(m.snapshot.soc_x10 == UINT16_MAX);
  /* 充电输入 0V 合法，不能误报 ADC 离线。 */
  Batch(&m, 12600, 0, 0U);
  assert(m.snapshot.valid_mask == 3U);
  assert(m.snapshot.voltage_mv[0] >= 12598U);
  assert(m.snapshot.soc_x10 >= 999U);
  assert(m.snapshot.flags == (BATTERY_FLAG_ONLINE | BATTERY_FLAG_SOC_ESTIMATED));
  /* 告警从本批电压确认，不能等显示 IIR 慢慢下降。 */
  Batch(&m, 10000, 12600, 640U);
  Batch(&m, 10000, 12600, 1280U);
  assert((m.snapshot.flags & 3U) == 0U);
  Batch(&m, 10000, 12600, 1920U);
  assert((m.snapshot.flags & 3U) == 3U);
  assert(m.snapshot.flags & BATTERY_FLAG_INPUT_PRESENT);
  Batch(&m, 10400, 11200, 2560U);
  assert((m.snapshot.flags & 3U) == 3U);
  assert(m.snapshot.flags & BATTERY_FLAG_INPUT_PRESENT);
  Batch(&m, 10600, 0, 3200U);
  assert((m.snapshot.flags & 3U) == BATTERY_FLAG_LOW);
  Batch(&m, 11200, 0, 3840U);
  assert((m.snapshot.flags & 3U) == 0U);
  assert(!(m.snapshot.flags & BATTERY_FLAG_INPUT_PRESENT));
  /* 单路失败立即失效，另一通道可继续有效；恢复前必须凑齐新批次。 */
  BatteryRawSample fail = {.raw = {0U, 0U}, .valid_mask = 2U};
  BatteryMonitor_Update(&m, &fail, 3860U);
  assert(m.snapshot.valid_mask == 2U);
  assert(m.snapshot.flags & BATTERY_FLAG_SAMPLE_FAULT);
  assert(!(m.snapshot.flags & BATTERY_FLAG_ONLINE));
  assert(m.snapshot.soc_x10 == UINT16_MAX);
  Batch(&m, 12000, 0, 4500U);
  assert(m.snapshot.valid_mask == 3U);
  assert(m.snapshot.error_count[0] == 1U);
  assert(m.snapshot.voltage_mv[0] >= 11998U); /* 恢复不沿用故障前滤波值 */
  s = m.snapshot;
  BatterySnapshot_Expire(&s, 6500U, 2000U);
  assert(s.valid_mask == 0U && s.soc_x10 == UINT16_MAX);
  assert(!(s.flags & BATTERY_FLAG_ONLINE));
  assert(s.sample_time_ms[0] == 4500U);
  /* 毫秒回绕不提前过期。 */
  s = m.snapshot;
  s.sample_time_ms[0] = s.sample_time_ms[1] = UINT32_MAX - 99U;
  BatterySnapshot_Expire(&s, 100U, 2000U);
  assert(s.valid_mask == 3U);
  s.sample_time_ms[0] = s.sample_time_ms[1] = 110U;
  BatterySnapshot_Expire(&s, 100U, 2000U);
  assert(s.valid_mask == 3U); /* now 在任务切换前获取，略早于快照时间 */
  /* 两种 ADC 饱和均拒绝；充电输入不能被误认为真实高压。 */
  fail = (BatteryRawSample){.raw = {65535U, 4095U}, .valid_mask = 3U};
  BatteryMonitor_Update(&m, &fail, 4600U);
  assert(m.snapshot.valid_mask == 0U);
  /* 去极值能剔除一高一低；保留 ADC 的真实量程差异。 */
  assert(BatteryMonitor_Init(&m, &config));
  BatteryRawSample raw = {.raw = {Raw(12000, 0), 0}, .valid_mask = 3U};
  for (unsigned i = 0; i < 32; ++i)
  {
    raw.raw[0] = Raw(12000, 0) + ((i == 0) ? 500U : 0U) - ((i == 1) ? 500U : 0U);
    BatteryMonitor_Update(&m, &raw, 1000U);
  }
  assert(m.snapshot.spread[0] == 1000U);
  assert(m.snapshot.voltage_mv[0] >= 11998U && m.snapshot.voltage_mv[0] <= 12001U);
  /* 输入拔除在单次样本生效，不等待显示滤波；批次结束也不能被旧均值重新置位。 */
  assert(BatteryMonitor_Init(&m, &config));
  Batch(&m, 12000, 15000, 1000U);
  assert(m.snapshot.flags & BATTERY_FLAG_INPUT_PRESENT);
  raw = (BatteryRawSample){.raw = {Raw(12000, 0), Raw(15000, 1)}, .valid_mask = 3U};
  for (unsigned i = 0; i < 31; ++i) { BatteryMonitor_Update(&m, &raw, 1020U); }
  raw.raw[1] = 0U;
  BatteryMonitor_Update(&m, &raw, 1040U);
  assert(!(m.snapshot.flags & BATTERY_FLAG_INPUT_PRESENT));
  assert(m.snapshot.latest_sample_time_ms[1] == 1040U);
  assert(m.snapshot.voltage_mv[1] > 14000U); /* 显示慢滤波尚未下降，控制已经关断 */
  puts("battery_monitor_test: PASS");
  return 0;
}
