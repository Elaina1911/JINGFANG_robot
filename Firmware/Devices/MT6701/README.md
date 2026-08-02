# MT6701 magnetic encoder

This module supports two MT6701 absolute magnetic encoders through the SSI
readout mode described in the local `Docs/MT6701_Rev.1.8_中文版.pdf`
datasheet.

## Current board binding

The temporary schematic exposes two SPI connectors. They are mapped as:

| Wheel | Connector/bus | SCK | DO/MISO | CSN | MOSI |
| --- | --- | --- | --- | --- | --- |
| Left | SPI4 | PE2 | PE5 | PF5 | PE6（可不接） |
| Right | SPI1 | PB3 | PG9 | PE4 | PD7（可不接） |

MT6701 SSI only needs `CSN`, `CLK` and `DO`. The MOSI pins are configured
because STM32 HAL full-duplex SPI uses dummy transmit bytes to generate clocks;
the MT6701 side can leave MOSI unconnected.

SPI mode is CPOL=0, CPHA=2EDGE: the chip changes DO on CLK rising edges and
the MCU samples on falling edges. Both buses use blocking 3-byte transfers and
manual CS control. This is short enough for the future 500-1000 Hz control
task and avoids DMA/cache complexity.

## Driver split

- `mt6701.c`: HAL-independent SSI frame parser, CRC6 check, status parsing,
  angle unwrapping and speed estimation.
- `mt6701_board.c`: concrete SPI1/SPI4 + CS pin binding.
- `magnetic_encoder.c`: optional service adapter that publishes the same
  `WheelSpeedFeedbackSnapshot` contract used by the wheel-speed controller.

The magnetic encoder service is not enabled by `App_Run()` yet. AB Hall remains
the active feedback path until bench validation decides whether MT6701 is the
primary wheel feedback, diagnostic redundancy or a later replacement.

## Frame format

The SSI frame is 24 bits, MSB first:

- bits 23..10: 14-bit absolute angle `D[13:0]`
- bits 9..6: magnetic/status bits `Mg[3:0]`
- bits 5..0: CRC6, polynomial `x^6 + x + 1`, over the 18-bit angle/status
  payload

Samples with CRC failure, magnetic field too strong/weak or overspeed are kept
diagnosable but are not marked valid for wheel feedback.
