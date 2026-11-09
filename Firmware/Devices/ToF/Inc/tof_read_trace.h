#ifndef TOF_READ_TRACE_H
#define TOF_READ_TRACE_H
#include <stdbool.h>
#include <stdint.h>
/* Counters belong to one initialization epoch; read-only device evidence. */
typedef struct {
  uint32_t result_count;
  uint32_t duplicate_count;
  uint8_t observed_stream_count;
  uint8_t accepted_stream_count;
  int8_t api_error;
  bool ready;
  bool has_accepted_count;
  bool ready_rearmed;
} TofReadTrace;
#endif
