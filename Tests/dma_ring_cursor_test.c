#include "dma_ring_cursor.h"

#include <assert.h>
#include <stdint.h>

static void TestProducerPositions(void)
{
  DmaRingCursor cursor;
  uint16_t produced;

  assert(!DmaRingCursor_Init(NULL, 256U));
  assert(!DmaRingCursor_Init(&cursor, 0U));
  assert(!DmaRingCursor_Init(&cursor, 100U));
  assert(DmaRingCursor_Init(&cursor, 256U));

  assert(DmaRingCursor_RecordPosition(&cursor, 64U, &produced));
  assert(produced == 64U);
  assert(DmaRingCursor_Available(&cursor) == 64U);

  assert(DmaRingCursor_RecordPosition(&cursor, 64U, &produced));
  assert(produced == 0U);

  assert(DmaRingCursor_RecordPosition(&cursor, 128U, &produced));
  assert(produced == 64U);
  assert(DmaRingCursor_RecordPosition(&cursor, 256U, &produced));
  assert(produced == 128U);
  assert(DmaRingCursor_Available(&cursor) == 256U);

  assert(!DmaRingCursor_RecordPosition(&cursor, 257U, &produced));
}

static void TestConsumeAndWrap(void)
{
  DmaRingCursor cursor;
  uint16_t produced;

  assert(DmaRingCursor_Init(&cursor, 256U));
  assert(DmaRingCursor_RecordPosition(&cursor, 128U, &produced));
  assert(DmaRingCursor_RecordPosition(&cursor, 256U, &produced));
  assert(DmaRingCursor_Consume(&cursor, 200U));
  assert(DmaRingCursor_Available(&cursor) == 56U);
  assert(DmaRingCursor_PhysicalIndex(&cursor, 0U) == 200U);

  assert(DmaRingCursor_RecordPosition(&cursor, 128U, &produced));
  assert(produced == 128U);
  assert(DmaRingCursor_Available(&cursor) == 184U);
  assert(!DmaRingCursor_Consume(&cursor, 185U));
}

static void TestOverrunKeepsNewestBytes(void)
{
  DmaRingCursor cursor;
  uint16_t produced;
  size_t dropped;

  assert(DmaRingCursor_Init(&cursor, 256U));
  assert(DmaRingCursor_RecordPosition(&cursor, 128U, &produced));
  assert(DmaRingCursor_RecordPosition(&cursor, 256U, &produced));
  assert(DmaRingCursor_RecordPosition(&cursor, 128U, &produced));
  assert(DmaRingCursor_Available(&cursor) == 256U);

  assert(DmaRingCursor_TrimOverrun(&cursor, &dropped));
  assert(dropped == 128U);
  assert(DmaRingCursor_Available(&cursor) == 256U);
  assert(DmaRingCursor_PhysicalIndex(&cursor, 0U) == 128U);
  assert(DmaRingCursor_Consume(&cursor, 256U));
  assert(DmaRingCursor_Available(&cursor) == 0U);
}

static void TestMonotonicCounterWrap(void)
{
  DmaRingCursor cursor;

  assert(DmaRingCursor_Init(&cursor, 256U));
  cursor.produced_total = 10U;
  cursor.consumed_total = UINT32_MAX - 5U;
  assert(DmaRingCursor_Available(&cursor) == 16U);
}

int main(void)
{
  TestProducerPositions();
  TestConsumeAndWrap();
  TestOverrunKeepsNewestBytes();
  TestMonotonicCounterWrap();
  return 0;
}
