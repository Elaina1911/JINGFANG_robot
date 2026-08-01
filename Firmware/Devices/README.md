# Device layer

Device modules translate board-level peripherals into domain-facing data. Each
driver should own one device lifecycle and expose values such as wheel speed,
IMU samples or supply status without leaking HAL handles upward.

DMA completion callbacks should only publish data or wake a task. Protocol
parsing and control work must not run inside the interrupt callback.

The two-wheel AB Hall encoder driver keeps quadrature decoding HAL-independent
and confines the current PC5/PC4 plus PA5/PA4 pin binding to
`Devices/Encoder/encoder_board.c`. TIM7 samples the GPIO inputs at 20 kHz; the
ISR only updates counters and edge timestamps.

The MT6701 magnetic encoder driver follows the same split. `mt6701.c` parses
the 24-bit SSI frame, checks CRC6, unwraps the 14-bit absolute angle and
estimates milli-rpm without HAL dependencies. `mt6701_board.c` binds the two
schematic SPI connectors: left on SPI1 (`PA5/PB4/PA4`) and right on SPI2
(`PA12/PB14/PA11`). The optional service adapter can publish magnetic feedback
through the shared wheel-speed feedback contract, but AB Hall remains the
active app path until bench validation chooses the primary source.
