#ifndef BATTERY_H
#define BATTERY_H
#include "battery_monitor.h"
/** @brief 建立低优先级采样任务；ADC 错误由快照报告，独立重试。 */
bool Battery_Start(const BatteryConfig *config);
bool Battery_GetSnapshot(uint32_t now_ms, BatterySnapshot *snapshot);
#endif
