# RZ7889 motor output integration

## Scope

This integration covers the three brushed-DC motor driver inputs shown in the
2026-07-27 schematics. It intentionally does not implement ADC/current sampling,
encoder feedback, chassis kinematics or closed-loop speed control.

## Signal mapping

| Motor | Driver input | MCU pin | PWM channel |
| --- | --- | --- | --- |
| 1 | `DRV1_FI` | PA7 | TIM3_CH2 |
| 1 | `DRV1_BI` | PA6 | TIM3_CH1 |
| 2 | `DRV2_FI` | PA3 | TIM2_CH4 |
| 2 | `DRV2_BI` | PA2 | TIM2_CH3 |
| 3 | `DRV3_FI` | PA1 | TIM2_CH2 |
| 3 | `DRV3_BI` | PA0 | TIM2_CH1 |

The backend uses 20 kHz edge-aligned PWM. Positive signed commands PWM `FI` and
hold `BI` low; negative commands hold `FI` low and PWM `BI`; zero holds both low.
The firmware never requests `FI=BI=1` brake mode.

## Architecture

- `Firmware/Devices/Motor`: HAL/RTOS-independent RZ7889 signed-command mapping.
- `Firmware/Platform`: STM32H723 TIM2/TIM3/GPIO adaptation and an ISR-safe forced-off latch.
- `Firmware/Services`: the only public motor-output gateway. Every non-zero update is gated by `RobotState_IsMotionAllowed()`.
- `Firmware/Control`: remains HAL/RTOS-independent and does not yet own a control task.
- `Firmware/App`: initializes the gateway and enforces a 10 ms fallback stop whenever motion is not allowed.

`Platform_Panic()` also forces all six compare registers to zero before disabling
interrupts. A future hardware protection interrupt should call
`MotorOutput_EmergencyStopFromISR()` and raise the matching robot fault in its
non-ISR recovery path.

## Validation before enabling motion

1. Verify PA0/PA1/PA2/PA3/PA6/PA7 are not repurposed when the CubeMX project is regenerated.
2. Scope all six pins at zero and non-zero duty before connecting motors.
3. Confirm each motor's physical forward direction; invert only at a board/chassis mapping boundary, not inside the RZ7889 truth table.
4. Test timeout, obstacle inhibit, fault, panic and emergency-stop paths with wheels lifted.
5. Measure driver and motor temperature under load. Current limiting is not implemented in firmware.
