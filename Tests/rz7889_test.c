/**
 * @file rz7889_test.c
 * @brief JINGFANG 巡检机器人 rz7889_test.c 主机测试。
 *
 * 本文件使用 UTF-8 中文 Doxygen 注释，说明测试夹具、输入边界和回归目标。
 */
#include "rz7889.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct
{
  uint16_t fi_duty;
  uint16_t bi_duty;
  unsigned int writes;
  bool accept_write;
} FakeInputs;

/** @brief 记录 RZ7889 逻辑层写入的 FI/BI 占空比。 */
static bool Fake_WriteInputs(void *context,
                             uint16_t fi_duty,
                             uint16_t bi_duty)
{
  FakeInputs *inputs = (FakeInputs *)context;

  inputs->fi_duty = fi_duty;
  inputs->bi_duty = bi_duty;
  inputs->writes++;
  return inputs->accept_write;
}

/** @brief 验证 RZ7889 FI/BI 互斥真值表和占空比限幅。 */
static void Test_TruthTableAndDuty(void)
{
  Rz7889InputDuty inputs;

  assert(Rz7889_ComputeInputs(2500, false, RZ7889_STOP_COAST, &inputs));
  assert(inputs.fi_duty == 2500U);
  assert(inputs.bi_duty == 0U);

  assert(Rz7889_ComputeInputs(-7500, false, RZ7889_STOP_COAST, &inputs));
  assert(inputs.fi_duty == 0U);
  assert(inputs.bi_duty == 7500U);

  assert(Rz7889_ComputeInputs(0, false, RZ7889_STOP_COAST, &inputs));
  assert(inputs.fi_duty == 0U);
  assert(inputs.bi_duty == 0U);

  assert(Rz7889_ComputeInputs(0, false, RZ7889_STOP_BRAKE, &inputs));
  assert(inputs.fi_duty == RZ7889_DUTY_MAX);
  assert(inputs.bi_duty == RZ7889_DUTY_MAX);
}

/** @brief 验证方向反相只交换 FI/BI，不改变零停机模式。 */
static void Test_DirectionInversion(void)
{
  Rz7889InputDuty inputs;

  assert(Rz7889_ComputeInputs(4000, true, RZ7889_STOP_COAST, &inputs));
  assert(inputs.fi_duty == 0U);
  assert(inputs.bi_duty == 4000U);

  assert(Rz7889_ComputeInputs(-4000, true, RZ7889_STOP_COAST, &inputs));
  assert(inputs.fi_duty == 4000U);
  assert(inputs.bi_duty == 0U);
}

/** @brief 验证空设备、空回调和越界占空比被拒绝。 */
static void Test_InvalidInputs(void)
{
  Rz7889InputDuty inputs;

  assert(!Rz7889_ComputeInputs(10001, false, RZ7889_STOP_COAST, &inputs));
  assert(!Rz7889_ComputeInputs(-10001, false, RZ7889_STOP_COAST, &inputs));
  assert(!Rz7889_ComputeInputs(0, false, (Rz7889StopMode)99, &inputs));
  assert(!Rz7889_ComputeInputs(0, false, RZ7889_STOP_COAST, NULL));
}

/** @brief 验证 RZ7889 初始化、设定占空比和停止 API 的调用顺序。 */
static void Test_DeviceApi(void)
{
  FakeInputs inputs = {
    .accept_write = true
  };
  Rz7889 device;

  assert(Rz7889_Init(&device, Fake_WriteInputs, &inputs, false));
  assert(inputs.writes == 1U);
  assert(inputs.fi_duty == 0U);
  assert(inputs.bi_duty == 0U);

  assert(Rz7889_SetDuty(&device, 6000));
  assert(inputs.writes == 2U);
  assert(inputs.fi_duty == 6000U);
  assert(inputs.bi_duty == 0U);

  assert(Rz7889_Stop(&device, RZ7889_STOP_BRAKE));
  assert(inputs.writes == 3U);
  assert(inputs.fi_duty == RZ7889_DUTY_MAX);
  assert(inputs.bi_duty == RZ7889_DUTY_MAX);

  inputs.accept_write = false;
  assert(!Rz7889_SetDuty(&device, -1000));
  assert(inputs.writes == 4U);
}

/** @brief 运行本文件的全部回归用例；任一 assert 失败都会返回非零结果。 */
int main(void)
{
  Test_TruthTableAndDuty();
  Test_DirectionInversion();
  Test_InvalidInputs();
  Test_DeviceApi();
  puts("rz7889_test: ok");
  return 0;
}
