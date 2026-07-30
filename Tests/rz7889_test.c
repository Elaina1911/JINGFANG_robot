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

static void Test_InvalidInputs(void)
{
  Rz7889InputDuty inputs;

  assert(!Rz7889_ComputeInputs(10001, false, RZ7889_STOP_COAST, &inputs));
  assert(!Rz7889_ComputeInputs(-10001, false, RZ7889_STOP_COAST, &inputs));
  assert(!Rz7889_ComputeInputs(0, false, (Rz7889StopMode)99, &inputs));
  assert(!Rz7889_ComputeInputs(0, false, RZ7889_STOP_COAST, NULL));
}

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

int main(void)
{
  Test_TruthTableAndDuty();
  Test_DirectionInversion();
  Test_InvalidInputs();
  Test_DeviceApi();
  puts("rz7889_test: ok");
  return 0;
}
