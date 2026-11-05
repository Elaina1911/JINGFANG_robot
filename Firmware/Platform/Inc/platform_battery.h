#ifndef PLATFORM_BATTERY_H
#define PLATFORM_BATTERY_H
#include <stdbool.h>
#include <stdint.h>
/** @brief 调用者独占 ADC2/ADC3；校准不改变 PG6 充电 MOS。 */
bool PlatformBattery_Calibrate(uint32_t channel);
bool PlatformBattery_Read(uint32_t channel, uint32_t *raw);
#endif
