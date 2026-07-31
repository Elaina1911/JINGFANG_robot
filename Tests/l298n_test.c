/**
 * @file l298n_test.c
 * @brief 独立电机实机目录中 L298N 转换核心的主机回归测试。
 */
#include "l298n.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct
{
  uint16_t input_a_duty;
  uint16_t input_b_duty;
  unsigned int calls;
  bool result;
  bool enabled;
} WriteCapture;

/** @brief 捕获底层双输入，不依赖 STM32 HAL。 */
static bool CaptureWrite(void *context,
                         uint16_t input_a_duty,
                         uint16_t input_b_duty,
                         bool enabled)
{
  WriteCapture *capture = (WriteCapture *)context;

  assert(capture != NULL);
  capture->input_a_duty = input_a_duty;
  capture->input_b_duty = input_b_duty;
  capture->enabled = enabled;
  capture->calls++;
  return capture->result;
}

/** @brief 覆盖正反转、方向反相、coast/brake 和越界拒绝。 */
int main(void)
{
  L298nInputDuty inputs;
  L298n device;
  WriteCapture capture = {.result = true};

  assert(L298n_ComputeInputs(2500, false, L298N_STOP_COAST, &inputs));
  assert(inputs.input_a_duty == 2500U);
  assert(inputs.input_b_duty == 0U);
  assert(inputs.enabled);

  assert(L298n_ComputeInputs(-3000, false, L298N_STOP_COAST, &inputs));
  assert(inputs.input_a_duty == 0U);
  assert(inputs.input_b_duty == 3000U);
  assert(inputs.enabled);

  assert(L298n_ComputeInputs(4000, true, L298N_STOP_COAST, &inputs));
  assert(inputs.input_a_duty == 0U);
  assert(inputs.input_b_duty == 4000U);
  assert(inputs.enabled);

  assert(L298n_ComputeInputs(0, false, L298N_STOP_COAST, &inputs));
  assert(inputs.input_a_duty == 0U);
  assert(inputs.input_b_duty == 0U);
  assert(!inputs.enabled);
  assert(L298n_ComputeInputs(0, false, L298N_STOP_BRAKE, &inputs));
  assert(inputs.input_a_duty == L298N_DUTY_MAX);
  assert(inputs.input_b_duty == L298N_DUTY_MAX);
  assert(inputs.enabled);

  assert(!L298n_ComputeInputs(10001, false, L298N_STOP_COAST, &inputs));
  assert(!L298n_ComputeInputs(-10001, false, L298N_STOP_COAST, &inputs));
  assert(!L298n_ComputeInputs(0, false, (L298nStopMode)99, &inputs));
  assert(!L298n_ComputeInputs(0, false, L298N_STOP_COAST, NULL));

  assert(L298n_Init(&device, CaptureWrite, &capture, false));
  assert(capture.calls == 1U);
  assert(capture.input_a_duty == 0U);
  assert(capture.input_b_duty == 0U);
  assert(!capture.enabled);
  assert(L298n_SetDuty(&device, 5000));
  assert(capture.input_a_duty == 5000U);
  assert(capture.input_b_duty == 0U);
  assert(capture.enabled);
  assert(L298n_Stop(&device, L298N_STOP_BRAKE));
  assert(capture.input_a_duty == L298N_DUTY_MAX);
  assert(capture.input_b_duty == L298N_DUTY_MAX);
  assert(capture.enabled);

  capture.result = false;
  assert(!L298n_SetDuty(&device, -5000));

  puts("l298n_test: ok");
  return 0;
}
