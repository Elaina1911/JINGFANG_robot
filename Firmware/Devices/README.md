# Device layer

Device modules translate board-level peripherals into domain-facing data. Each
driver should own one device lifecycle and expose values such as wheel speed,
IMU samples or supply status without leaking HAL handles upward.

DMA completion callbacks should only publish data or wake a task. Protocol
parsing and control work must not run inside the interrupt callback.

The two-wheel AB Hall path confines its PD12/PD13 plus PC6/PC7 timer binding to
`Devices/Encoder/encoder_board.c`. TIM4/TIM8 perform quadrature decoding in
hardware, while the speed estimator and service interface remain HAL-independent.
The formal App selects this path by default.

The MT6701 magnetic encoder driver follows the same split. `mt6701.c` parses
the 24-bit SSI frame, checks CRC6, unwraps the 14-bit absolute angle and
estimates milli-rpm without HAL dependencies. `mt6701_board.c` binds the two
schematic SPI connectors: left on SPI1 (`PA5/PB4/PA4`) and right on SPI2
(`PA12/PB14/PA11`). The service adapter publishes magnetic feedback through
the shared wheel-speed feedback contract and can replace AB Hall through the
compile-time feedback-source setting.
