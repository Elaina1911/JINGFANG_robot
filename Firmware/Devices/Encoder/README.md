# Wheel AB Hall encoder driver

The 2026-08-01 production board supports AB Hall feedback on these GPIOs. The
formal App selects this source by default; MT6701 remains an alternative:

| Wheel/driver | Phase A | Phase B |
| --- | --- | --- |
| Left / DRV1 | PC5 | PC4 |
| Right / DRV2 | PC7 | PC6 |

The driver samples GPIO at 20 kHz from TIM7 and decodes the two quadrature state
machines in the timer ISR. The ISR reads GPIO `IDR` directly, updates counters
and records the latest edge timing; it does not call RTOS APIs.

`quadrature_decoder` is HAL-independent and only owns the four-state AB decode,
signed count, direction inversion and invalid-transition counter. `encoder_board`
is the only place that binds the board pins and TIM7. To move the signals later,
change CubeMX and the bindings in `encoder_board.c`.

The service layer converts raw counts to wheel speed through
`WheelSpeedEstimator`. The Hall signals are assumed to be on the motor shaft;
with 12 pole pairs, x4 decode and a 30:1 reduction, the wheel-side setting is
`counts_per_revolution = 12 * 4 * 30 = 1440`. If the sensor is mounted after
the gearbox, remove the reduction factor. The drive-board marking that
mentioned 12 PPR still needs bench validation against one measured wheel turn.
