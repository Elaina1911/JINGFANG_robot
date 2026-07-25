#ifndef DMA_RING_CURSOR_H
#define DMA_RING_CURSOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  volatile uint32_t produced_total;
  uint32_t consumed_total;
  uint16_t last_position;
  uint16_t capacity;
} DmaRingCursor;

bool DmaRingCursor_Init(DmaRingCursor *cursor, uint16_t capacity);
void DmaRingCursor_Reset(DmaRingCursor *cursor);
bool DmaRingCursor_RecordPosition(DmaRingCursor *cursor, uint16_t position,
                                  uint16_t *produced_bytes);
size_t DmaRingCursor_Available(const DmaRingCursor *cursor);
bool DmaRingCursor_TrimOverrun(DmaRingCursor *cursor,
                               size_t *dropped_bytes);
bool DmaRingCursor_Consume(DmaRingCursor *cursor, size_t length);
size_t DmaRingCursor_PhysicalIndex(const DmaRingCursor *cursor,
                                   size_t offset);

#ifdef __cplusplus
}
#endif

#endif /* DMA_RING_CURSOR_H */
