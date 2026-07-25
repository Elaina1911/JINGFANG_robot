#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  uint32_t valid_frames;
  uint32_t length_errors;
  uint32_t crc_errors;
  uint32_t uart_error_events;
  uint32_t dma_overrun_bytes;
} CommunicationStats;

bool Communication_Start(uint16_t max_fragment_length);
CommunicationStats Communication_GetStats(void);

#ifdef __cplusplus
}
#endif

#endif /* COMMUNICATION_H */
