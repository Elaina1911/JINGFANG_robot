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
