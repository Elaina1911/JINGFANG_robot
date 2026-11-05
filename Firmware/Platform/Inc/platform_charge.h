/** @brief 充电通路 PG6 高电平使能；GPIO 回读不是电流反馈。 */
#ifndef PLATFORM_CHARGE_H
#define PLATFORM_CHARGE_H
#include <stdbool.h>
bool PlatformCharge_SetEnabled(bool enabled);
#endif
