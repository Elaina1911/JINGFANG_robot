#include "dma_ring_cursor.h"

bool DmaRingCursor_Init(DmaRingCursor *cursor, uint16_t capacity)
{
  if ((cursor == NULL) || (capacity == 0U) ||
      ((capacity & (uint16_t)(capacity - 1U)) != 0U))
  {
    return false;
  }

  cursor->capacity = capacity;
  DmaRingCursor_Reset(cursor);
  return true;
}

void DmaRingCursor_Reset(DmaRingCursor *cursor)
{
  if (cursor == NULL)
  {
    return;
  }

  cursor->produced_total = 0U;
  cursor->consumed_total = 0U;
  cursor->last_position = 0U;
}

bool DmaRingCursor_RecordPosition(DmaRingCursor *cursor, uint16_t position,
                                  uint16_t *produced_bytes)
{
  uint16_t normalized_position;
  uint16_t delta;

  if ((cursor == NULL) || (produced_bytes == NULL) ||
      (cursor->capacity == 0U) || (position > cursor->capacity))
  {
    return false;
  }

  normalized_position = (position == cursor->capacity) ? 0U : position;
  delta = (normalized_position >= cursor->last_position)
              ? (uint16_t)(normalized_position - cursor->last_position)
              : (uint16_t)(cursor->capacity - cursor->last_position +
                           normalized_position);
  cursor->last_position = normalized_position;
  cursor->produced_total += delta;
  *produced_bytes = delta;
  return true;
}

size_t DmaRingCursor_Available(const DmaRingCursor *cursor)
{
  uint32_t available;

  if ((cursor == NULL) || (cursor->capacity == 0U))
  {
    return 0U;
  }

  available = cursor->produced_total - cursor->consumed_total;
  if (available > cursor->capacity)
  {
    available = cursor->capacity;
  }

  return (size_t)available;
}

bool DmaRingCursor_TrimOverrun(DmaRingCursor *cursor,
                               size_t *dropped_bytes)
{
  uint32_t available;
  uint32_t dropped;

  if ((cursor == NULL) || (dropped_bytes == NULL) ||
      (cursor->capacity == 0U))
  {
    return false;
  }

  available = cursor->produced_total - cursor->consumed_total;
  if (available <= cursor->capacity)
  {
    *dropped_bytes = 0U;
    return false;
  }

  dropped = available - cursor->capacity;
  cursor->consumed_total += dropped;
  *dropped_bytes = (size_t)dropped;
  return true;
}

bool DmaRingCursor_Consume(DmaRingCursor *cursor, size_t length)
{
  if ((cursor == NULL) || (length > DmaRingCursor_Available(cursor)))
  {
    return false;
  }

  cursor->consumed_total += (uint32_t)length;
  return true;
}

size_t DmaRingCursor_PhysicalIndex(const DmaRingCursor *cursor,
                                   size_t offset)
{
  if ((cursor == NULL) || (cursor->capacity == 0U))
  {
    return 0U;
  }

  return ((size_t)cursor->consumed_total + offset) &
         ((size_t)cursor->capacity - 1U);
}
