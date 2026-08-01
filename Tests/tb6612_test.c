/**
 * @file tb6612_test.c
 * @brief 独立电机实机目录中 TB6612 转换核心的主机回归测试。
 */
#include "tb6612.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef struct
{
  uint16_t pwm_duty;
  bool input_1;
  bool input_2;
  bool enabled;
  unsigned int calls;
  bool result;
} WriteCapture;

/** @brief 捕获底层 PWMA/PWMB 和 AIN/BIN 状态，不依赖 STM32 HAL。 */
static bool CaptureWrite(void *context,
                         uint16_t pwm_duty,
                         bool input_1,
                         bool input_2,
                         bool enabled)
{
  WriteCapture *capture = (WriteCapture *)context;

  assert(capture != NULL);
  capture->pwm_duty = pwm_duty;
  capture->input_1 = input_1;
  capture->input_2 = input_2;
  capture->enabled = enabled;
  capture->calls++;
  return capture->result;
}

/** @brief 覆盖正反转、方向反相、滑行/刹车和越界拒绝。 */
int main(void)
{
  Tb6612InputState state;
  Tb6612 device;
  WriteCapture capture = {.result = true};

  assert(Tb6612_ComputeState(2500, false, TB6612_STOP_COAST, &state));
  assert(state.pwm_duty == 2500U);
  assert(state.input_1);
  assert(!state.input_2);
  assert(state.enabled);

  assert(Tb6612_ComputeState(-3000, false, TB6612_STOP_COAST, &state));
  assert(state.pwm_duty == 3000U);
  assert(!state.input_1);
  assert(state.input_2);
  assert(state.enabled);

  assert(Tb6612_ComputeState(4000, true, TB6612_STOP_COAST, &state));
  assert(state.pwm_duty == 4000U);
  assert(!state.input_1);
  assert(state.input_2);
  assert(state.enabled);

  assert(Tb6612_ComputeState(0, false, TB6612_STOP_COAST, &state));
  assert(state.pwm_duty == 0U);
  assert(!state.input_1);
  assert(!state.input_2);
  assert(!state.enabled);

  assert(Tb6612_ComputeState(0, false, TB6612_STOP_BRAKE, &state));
  assert(state.pwm_duty == TB6612_DUTY_MAX);
  assert(state.input_1);
  assert(state.input_2);
  assert(state.enabled);

  assert(!Tb6612_ComputeState(10001, false, TB6612_STOP_COAST, &state));
  assert(!Tb6612_ComputeState(-10001, false, TB6612_STOP_COAST, &state));
  assert(!Tb6612_ComputeState(0, false, (Tb6612StopMode)99, &state));
  assert(!Tb6612_ComputeState(0, false, TB6612_STOP_COAST, NULL));

  assert(Tb6612_Init(&device, CaptureWrite, &capture, false));
  assert(capture.calls == 1U);
  assert(capture.pwm_duty == 0U);
  assert(!capture.input_1);
  assert(!capture.input_2);
  assert(!capture.enabled);

  assert(Tb6612_SetDuty(&device, 5000));
  assert(capture.pwm_duty == 5000U);
  assert(capture.input_1);
  assert(!capture.input_2);
  assert(capture.enabled);

  assert(Tb6612_Stop(&device, TB6612_STOP_BRAKE));
  assert(capture.pwm_duty == TB6612_DUTY_MAX);
  assert(capture.input_1);
  assert(capture.input_2);
  assert(capture.enabled);

  capture.result = false;
  assert(!Tb6612_SetDuty(&device, -5000));

  puts("tb6612_test: ok");
  return 0;
}
