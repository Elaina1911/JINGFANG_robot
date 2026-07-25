# Device layer

Device modules translate board-level peripherals into domain-facing data. Each
driver should own one device lifecycle and expose values such as wheel speed,
IMU samples or supply status without leaking HAL handles upward.

DMA completion callbacks should only publish data or wake a task. Protocol
parsing and control work must not run inside the interrupt callback.
