/**
 * @file dma_ring_cursor_test.c
 * @brief JINGFANG 巡检机器人 dma_ring_cursor_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "dma_ring_cursor.h"

#include <assert.h>
#include <stdint.h>

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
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

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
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

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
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

/** @brief 验证该测试函数覆盖的模块行为契约和边界条件。 */
static void TestMonotonicCounterWrap(void)
{
  DmaRingCursor cursor;

  assert(DmaRingCursor_Init(&cursor, 256U));
  cursor.produced_total = 10U;
  cursor.consumed_total = UINT32_MAX - 5U;
  assert(DmaRingCursor_Available(&cursor) == 16U);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  TestProducerPositions();
  TestConsumeAndWrap();
  TestOverrunKeepsNewestBytes();
  TestMonotonicCounterWrap();
  return 0;
}
