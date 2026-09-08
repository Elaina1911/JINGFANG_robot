# Wheel AB Hall encoder driver

The 2026-08-17 production board supports AB Hall feedback on these pins. The
formal App selects this source by default; MT6701 remains an alternative:

| Wheel/driver | Phase A | Phase B |
| --- | --- | --- |
| Left / DRV1 | PD12 | PD13 |
| Right / DRV2 | PC6 | PC7 |

TIM4 and TIM8 run in hardware encoder mode and continuously decode both
quadrature channels. Task context periodically reads each 16-bit CNT and extends
it to signed 32-bit position using wrap-safe subtraction; no sampling ISR is used.

`WheelSpeedEstimator` remains HAL-independent. `encoder_board` is the only place
that binds the wheels to TIM4/TIM8 and applies board direction inversion. To move
the signals later, change CubeMX and the bindings in `encoder_board.c`.

The service layer converts raw counts to wheel speed through
`WheelSpeedEstimator`. The Hall signals are assumed to be on the motor shaft;
with 12 pole pairs, x4 decode and a 30:1 reduction, the wheel-side setting is
`counts_per_revolution = 12 * 4 * 30 = 1440`. If the sensor is mounted after
the gearbox, remove the reduction factor. The drive-board marking that
mentioned 12 PPR still needs bench validation against one measured wheel turn.
