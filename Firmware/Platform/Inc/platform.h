#ifndef PLATFORM_H
#define PLATFORM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void Platform_Init(void);
uint32_t Platform_TimeMilliseconds(void);
uint32_t Platform_MillisecondsToKernelTicks(uint32_t milliseconds);
void Platform_Panic(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_H */
