# JINGFANG robot firmware architecture

## Design goals

The firmware keeps CubeMX-generated code separate from robot behavior. Hardware
interrupts and DMA handle data movement, FreeRTOS organizes concurrent work, and
the application state machine owns the final permission to move.

## Layers

- `Core/` and `Drivers/`: generated startup, HAL and interrupt glue. Business
  logic must not be added outside CubeMX user-code regions.
- `Firmware/Platform/`: MCU/RTOS adaptation such as time, panic handling,
  watchdog and memory placement.
- `Firmware/Devices/`: future motor, encoder, IMU and power-device drivers.
- `Firmware/Protocol/`: byte-level framing, encoding, decoding, compatibility
  and protocol error mapping. It may use platform transport and CRC services,
  but does not own robot behavior.
- `Firmware/Services/`: communication, parameters, telemetry and robot safety
  state.
- `Firmware/Control/`: future kinematics, odometry and closed-loop control. This
  layer should remain independent of HAL and FreeRTOS.
- `Firmware/App/`: startup and task composition only.

## Runtime model

The CubeMX `systemTask` calls `App_Run()` every 10 ms. It currently maintains the
safe robot state and command timeout. Motor control tasks will be created only
after the motor and encoder interfaces are fixed.

Planned execution model:

| Execution unit | Trigger | Responsibility |
| --- | --- | --- |
| Protection ISR | Hardware fault input | Immediately disable motor output; no RTOS calls |
| Control task | Dedicated timer notification, 500-1000 Hz | Encoder sampling and wheel control |
| Communication task | UART DMA HT/TC/idle event | Zero-copy frame decoding and communication error recovery |
| System task | 10 ms | Safety state, command timeout and watchdog supervision |
| Telemetry task | 20-100 ms | Low-priority status transmission |

Velocity commands must use a latest-value mailbox with a timestamp. They must
not form a backlog in a FIFO queue. A command older than 250 ms prevents motion
and raises `ROBOT_FAULT_COMMAND_TIMEOUT`.

## State model

`BOOT -> STANDBY -> ACTIVE` is the normal path. Any active fault moves the robot
to `FAULT`. Enabling requires a fresh command and zero active faults. Clearing
all faults returns the state to `STANDBY`; it never re-enables motion directly.

## STM32H7 constraints

- DMA1/2 cannot access DTCM. The USART1 RX DMA ring is explicitly placed in the
  `RAM_D2` `.dma_buffer` section.
- D-cache remains disabled until `RAM_D2` is configured as non-cacheable or an
  explicit cache-maintenance policy is implemented.
- Interrupts that call RTOS APIs use priorities numerically greater than or
  equal to `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (currently 5).
- HAL time uses TIM6; SysTick is reserved for FreeRTOS.
- CRC is configured for CRC16-Modbus and owned by the communication task.
  Other tasks must not access the hardware CRC concurrently.

## USART1 receive path

USART1 uses `HAL_UARTEx_ReceiveToIdle_DMA()` with a 1024-byte circular DMA
buffer. The DMA buffer is the ring buffer; interrupt callbacks do not copy
payload bytes. HT, TC and IDLE events only advance a monotonic producer cursor
and set a communication-task flag. The RX DMA half-transfer interrupt must stay
enabled because a full circular-buffer turn cannot be inferred from position 0
alone.

The communication task retains the consumer cursor at a candidate frame start
until the full frame is available. CRC is calculated directly over one or two
ring spans. A valid fragment is exposed as at most two read-only payload spans,
which remain valid only during the synchronous parser callback. A future image
sink must copy data if it needs to retain it after the callback returns.

The parser consumes noise one byte at a time until `AA 55`, retains partial
frames across DMA events, parses multiple concatenated frames, rejects declared
payload lengths above the configured 128-byte limit, and resynchronizes after
CRC errors. UART overrun or DMA errors trigger task-context reception recovery.

## Pending decisions

- chassis type and wheel count;
- motor driver electrical interface and emergency-stop behavior;
- encoder type, resolution and timer allocation;
- IMU model and sample rate;
- external crystal frequency and acceptable clock tolerance.
- image-fragment storage sink and ACK/NACK transmit path;
- final decision on whether `RAM_D2` will remain non-cacheable when D-cache is enabled.
