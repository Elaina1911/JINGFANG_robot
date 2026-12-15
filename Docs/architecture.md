# JINGFANG robot firmware architecture

## Design goals

The firmware keeps CubeMX-generated code separate from robot behavior. Hardware
interrupts and DMA handle data movement, FreeRTOS organizes concurrent work, and
the application state machine owns the final permission to move.

## Layers

- `Core/` and `Drivers/`: generated startup, HAL and interrupt glue. Business
  logic must not be added outside CubeMX user-code regions.
  `JINGFANG_robot.ioc` is the source of truth for clocks, pins, DMA and peripheral
  parameters. Generated `MX_*_Init()` functions must keep CubeMX's native shape;
  shared handwritten helpers must not replace generated peripheral assignments.
  SPI1 and SPI2 therefore repeat their generated fields intentionally, so a
  future Generate Code operation recreates equivalent initialization.
- `Firmware/Platform/`: MCU/RTOS adaptation such as time, panic handling,
  watchdog and memory placement.
- `Firmware/Devices/`: motor, AB Hall encoder, MT6701, IMU and
  power-device drivers. The HAL-independent RZ7889 and quadrature decoder cores
  plus concrete two-wheel timer/GPIO bindings live here. The MT6701 SSI parser
  and angle tracker stay HAL-independent, while its SPI1/SPI2 board binding is
  isolated in the device layer. The Hiwonder 10-axis UART parser and its USART2
  service adapter stay HAL-independent at the protocol boundary; the service
  owns fixed-baud runtime configuration and latest snapshot publication. VL53L0X/VL53L1X ST API
  cores and their board-independent ToF wrappers also live here; obstacle
  decisions do not belong in the vendor drivers.
- `Firmware/Protocol/`: byte-level framing, encoding, decoding, compatibility
  and protocol error mapping. It may use platform transport and CRC services,
  but does not own robot behavior.
- `Firmware/Services/`: communication, IMU, parameters, telemetry and robot
  safety state.
- `Firmware/Control/`: incremental PID, wheel-speed controller, kinematics,
  odometry and closed-loop control. This layer should remain independent of HAL
  and FreeRTOS.
- `Firmware/App/`: startup and task composition only.

## Validation boundaries

Public cross-module entry points validate caller-owned pointers, ranges and
state once. Private helpers may rely on invariants established by their owning
module and must not repeat the same full validation in high-frequency paths.
The final hardware-output boundary retains an independent safety gate even when
upstream control data is valid. Sequence/version checks around ISR/task or
single-writer/single-reader snapshots are consistency checks, not redundant
argument validation, and therefore remain in every read transaction.

For the motor path, `Rz7889_ComputeInputs()` owns duty-range and FI/BI mutual
exclusion checks, while the private board callback retains binding/timer
lifecycle checks and does not repeat the duty-range validation.
`MotorOutput_SetDuty()` intentionally checks motion permission before and after
the hardware write to close the concurrent-fault window. Control-cycle failures
coast immediately because the robot state can still be motion-allowed; the
system loop then performs its single periodic `MotorOutput_EnforceSafety()`.

## Host-test boundary

`Tests/` is a host-only verification layer and is never linked into the
`JINGFANG_robot` firmware target. Pure logic is tested against the production
source directly; service tests replace board, RTOS and UART edges with explicit
stubs. Current coverage includes protocol/CRC/stream parsing, UART DMA ring
cursor and zero-copy spans, communication field encoding and command sequence
windows, AB Hall/MT6701 snapshot adapters, IMU/ToF service lifecycle, motor
safety output, kinematics, controllers, PID and obstacle hysteresis. STM32 pin
mux, vendor ToF APIs, actual SPI/I2C timing and task scheduling still require
target or bench tests.

## Runtime model

The CubeMX `systemTask` runs at `osPriorityHigh`, calls `App_Run()`, composes the
runtime services and currently executes the single validation control chain every
10 ms: command mailbox -> feedback snapshots -> `ChassisController` ->
`MotorOutput`. It then updates the safety state and enforces zero output when
motion is not allowed. The communication, IMU and obstacle services each own one
`osPriorityAboveNormal` task. After bench validation, that same chain will move
as a whole to one timer-notified 500-1000 Hz control task; the system task will
retain safety, state and watchdog duties only.

Current and planned execution model:

| Execution unit | Trigger | Priority | Responsibility |
| --- | --- | --- | --- |
| Protection ISR | Hardware fault input | Above RTOS-callable IRQs | Immediately disable motor output; no RTOS calls |
| AB encoder hardware | TIM4/TIM8 encoder mode | Hardware | Decode both AB channels and maintain 16-bit wheel counters; no sampling ISR |
| Control task (current validation path) | 10 ms system-task loop | High | Single owner of command read, feedback read, incremental PID, odometry and motor write; temporary until high-rate migration |
| Control task (planned) | Dedicated timer notification, 500-1000 Hz | Realtime | Move the complete current control chain here, with no parallel writer |
| System task | 10 ms | High | Safety state, command timeout and future watchdog supervision; no motor-control calculation after migration |
| Communication task | UART DMA HT/TC/idle event | AboveNormal | Zero-copy frame decoding and communication error recovery |
| IMU task | UART DMA HT/TC/idle event | AboveNormal | Fixed 921600 runtime report configuration, report parsing, latest snapshot publication and recovery |
| Obstacle task | 10 ms poll; sensors measure every 33-40 ms | AboveNormal | ToF lifecycle owner, readiness/freshness, recovery requests and snapshot publication |
| ToF recovery task | Queued per-sensor startup requests | Low | Blocking initialization only; atomic completion handoff, no policy or snapshot writes |
| Telemetry task (planned) | 20-100 ms | BelowNormal | Low-priority status transmission |

Velocity commands must use a latest-value mailbox with a timestamp. They must
not form a backlog in a FIFO queue. A command older than 250 ms prevents motion
and raises `ROBOT_FAULT_COMMAND_TIMEOUT`.

## ROS navigation boundary

The upper computer is the right place for localization and planning:

- `wheel_odom` from the wheel encoders and `imu/data` from the IMU are fused by
  `robot_localization` to produce `odom -> base_link`;
- `AMCL` corrects `map -> odom`;
- `Nav2` consumes the fused pose and publishes `cmd_vel`;
- the STM32 side never runs SLAM, AMCL or Nav2; navigation continues to use
  continuous twist, while the optional manual-control adapter converts normalized
  joystick axes or UI direction bits into the same `ChassisTwist` path.

The UART link therefore has one motion data path: ROS can send `CMD_CHASSIS_TWIST`,
and mapping teleoperation can send `CMD_MANUAL_CONTROL`; both overwrite the same
latest-value mailbox and share sequence/TTL/safety semantics. The upper computer
must arbitrate navigation and teleoperation before writing the serial port. `ToF`
can feed both the MCU hard-stop path and an upper-level obstacle topic, but the
emergency-stop and motion-inhibit logic must remain valid even if ROS is disconnected.

## State model

`BOOT -> STANDBY -> ACTIVE` is the normal path. Any active fault moves the robot
to `FAULT`. Enabling requires a fresh command, zero active faults and zero
motion-inhibit bits. Clearing all faults returns the state to `STANDBY`; it
never re-enables motion directly.

`active_faults` and `state_value` are protected by one short state-transition lock.
They remain atomic for diagnostic readers, but fault raise/clear and state changes
are serialized as one operation so a concurrent health callback cannot publish a
non-zero fault mask together with `STANDBY`.

Motion inhibits are non-latching conditions such as a front obstacle or a ToF
sensor becoming unavailable. They can stop an active robot without converting
an ordinary obstacle into a latched fault. The obstacle service owns its sensor
fault/inhibit bits and clears them only after all sensors publish valid data.
Fault ownership must still be formalized for the remaining fault bits. The
current motor-output path gates every non-zero PWM update with
`RobotState_IsMotionAllowed()`. In addition, the formal application has the
compile-time `APP_MOTION_OUTPUT_ENABLED` gate, currently `1`: the formal App can
accept ACTIVE/MANUAL/DOCK_ASSIST after the normal fresh-command and health checks.
The final PWM gate remains independent. `RobotState` applies an App-selected
optional-sensor policy: the current mapping profile keeps IMU/ToF faults and ToF
inhibits in telemetry but does not use them as motion blockers. ESTOP, command
timeouts, communication, scheduler, controller, hardware and internal faults remain
mandatory blockers.

## Motor output path

The current chassis baseline is a two-wheel differential drive: 130 mm wheel
diameter, 300 mm track width, one left drive wheel and one right drive wheel.
Those constants are the kinematics baseline for control, odometry and ROS
bridging until the hardware changes.

The current motor hardware uses two RZ7889 bridges. DRV1 is assigned to the
left wheel and DRV2 to the right wheel until the harness is checked on the
bench. CubeMX owns the pin mux and current 5 kHz wheel PWM configuration:

| Wheel/driver | FI input | BI input | Timer |
| --- | --- | --- | --- |
| Left / DRV1 | PA7 | PA6 | TIM3 CH2 / CH1 |
| Right / DRV2 | PA3 | PA2 | TIM2 CH4 / CH3 |

DRV3 is reserved for the lift-rod actuator, not a third chassis wheel. Its
current FI/BI mapping is FI=PA1 and BI=PA0, both configured as low-speed GPIO
outputs with a safe low boot state. Bench testing confirmed that FI=1/BI=0
raises the lift. The actuator provides its own end-of-travel protection, so the
MCU does not need external limit-switch or endpoint-position handling. The
formal App now owns DRV3 through `LiftBoard` and the non-blocking
`LiftActuator` service. `CMD_LIFT_CONTROL(0x16)` publishes a latest-value
STOP/UP/DOWN request with a bounded 50..1000 ms TTL; the App task is the only
normal hardware writer. A direction reversal first holds FI=BI=0 for one full
10 ms App period. Timeout, estop and critical system faults force double-low,
and a safety-stopped command is invalidated so it cannot resume after fault
release. Lift commands do not refresh the chassis Twist watchdog. The service
is intentionally excluded from chassis kinematics, wheel PID and odometry.
`TELEM_LIFT_STATE(0x89)` reports the requested and applied direction plus the
stop reason, but never claims a physical height because no position feedback is
available.

`TELEM_MOTOR_DIAG(0x8A)` follows the wheel-odometry period and reads a
non-blocking atomic latest-value snapshot. The App control chain is its only
writer; Communication only reads it. It separates wheel targets, measured
speeds, PID duty requests and MotorOutput acceptance, but does not describe a
successful software write as physical PWM feedback.

`Tests/LiftTest/` remains a separate one-shot pin/direction bring-up firmware.
It drives DRV3 with mutually-exclusive GPIO high/low levels. The standalone
target applies one 32-second FI-direction raising run and then coasts forever.
The RZ7889 motor-test target reuses the same bounded lift step and only after it
finishes runs the two-wheel PID for 7 seconds. Both test targets stay outside
the formal chassis App. Because no
endpoint feedback is exposed to the MCU, the test reports direction but does
not infer whether the mechanism is currently at an endpoint.

The RZ7889 device core converts a signed normalized duty command into FI/BI
according to the vendor truth table and has no HAL dependency. `motor_board.c`
is the only concrete timer/channel mapping for DRV1/DRV2. `MotorOutput` is the only intended
non-zero PWM gateway and checks `RobotState_IsMotionAllowed()` both before and
after a write. A board write failure coasts both motors and raises
`ROBOT_FAULT_HARDWARE`.

For bench bring-up there is a separate `JINGFANG_motor_test` firmware target
under `Tests/MotorTest/`. It reuses the generated HAL/FreeRTOS layer, platform
registration, `RobotState`, `MotorOutput` and the production MT6701 feedback,
but does not start the formal application, IMU, ToF or upper-computer service.
The current bounded sequence raises DRV3 for 32 seconds, then runs the two wheel
speed loops at 40 rpm for 7 seconds and coasts all outputs. The wheels must be
lifted off the ground and both MT6701 sensors connected before downloading it.

FI=BI=0 (bridge outputs open) is the boot, standby, fault and inhibit default.
FI=BI=1 braking is available explicitly but is not used automatically until
mechanical stopping distance, current and drivetrain shock are measured. The
formal ACTIVE path is now enabled, but timer startup alone or a serial mode command
still cannot bypass RobotState, sensor and command freshness gates. The 10 ms
system-task enforcement is an interim safety backstop; a later 500-1000 Hz
control task and an MCU-independent emergency-stop path are still required.

The controller interface intentionally does not expose `yaw_rate_mdps` yet.
Angular-rate damping/feed-forward is a future control requirement only after the
IMU rate frame, sign convention and tuning plan are recorded; it must be added
to the high-rate chain as a documented interface change rather than reintroduced
as an unused field.

## AB Hall encoder path

The 2026-08-17 production board routes each wheel's two Hall phases to one
timer encoder interface:

| Wheel/driver | Phase A | Phase B | Decode |
| --- | --- | --- | --- |
| Left / DRV1 | PD12 / TIM4_CH1 | PD13 / TIM4_CH2 | TIM4 encoder mode |
| Right / DRV2 | PC6 / TIM8_CH1 | PC7 / TIM8_CH2 | TIM8 encoder mode |

Both timers use encoder mode TI12 and digital input filter 4. The hardware
counts continuously without CPU intervention. The 10 ms encoder service reads
both 16-bit counters and extends them using signed modular differences, so normal
0/65535 wraparound does not lose position.

The decoder core is HAL-independent and tracks signed count plus invalid
double-transition count for missed edges, bounce or wiring faults. The encoder
service publishes a 10 ms snapshot with raw count, rpm in milli-rpm, last edge
time, last edge period, phase state and invalid-transition counters.
It also exports a source-agnostic wheel-speed snapshot so the control layer can
accept AB Hall or magnetic encoder feedback through the same contract.
`WheelSpeedEstimator` uses the user-specified 12 pole pairs with x4 decode and
the 56:1 motor-to-wheel reduction, therefore 2688 counts per wheel mechanical
revolution. It uses window averaging when
multiple counts arrive in one service interval, latest-edge period estimation
for single-count low-speed updates, and a configurable timeout before reporting
zero speed. The current hardware input is 12 pole pairs; the temporary
schematic's 12 PPR wording still needs one measured wheel turn to confirm
whether it describes pole pairs or an already-geared pulse count.

The control layer uses `WheelSpeedFeedbackSnapshot`, `IncrementalPid` and
`WheelSpeedController` to keep PID math source-agnostic. The controller cares
about freshness and the requested setpoint; it does not care whether the speed
came from AB Hall or MT6701.

## MT6701 magnetic encoder path

The 2026-08-01 production schematic exposes two SPI connectors for two MT6701
SSI sensors:

| Wheel | Bus | SCK | DO/MISO | CSN | MOSI |
| --- | --- | --- | --- | --- | --- |
| Left | SPI1 | PA5 | PB4 | PA4 | NC |
| Right | SPI2 | PA12 | PB14 | PA11 | NC |

MT6701 SSI uses `CSN`, `CLK` and `DO`; MOSI is configured only because the STM32
HAL full-duplex read sends dummy bytes to generate the clock. Both buses use
manual CS, CPOL=0 and CPHA=2EDGE so data is sampled on the falling edge after
the sensor changes DO on the rising edge. The configured prescaler is 128,
which keeps transfers conservative versus the datasheet's minimum 64 ns clock
period.

`mt6701.c` parses the 24-bit frame as 14-bit absolute angle, 4-bit status and
6-bit CRC. It validates CRC6 (`x^6 + x + 1`), rejects magnetic field too
strong/weak and overspeed samples from feedback, unwraps the absolute angle
across zero and reports position count plus milli-rpm. `mt6701_board.c` owns
the two concrete SPI/CS bindings. `MagneticEncoder` publishes the same
`WheelSpeedFeedbackSnapshot` used by the wheel-speed controller and is the
production App feedback selected by `APP_WHEEL_FEEDBACK_SOURCE`; the current
default is `APP_WHEEL_FEEDBACK_AB_HALL`, while `APP_WHEEL_FEEDBACK_MT6701` selects
the two SPI magnetic encoders. Direction signs still require wheel-off-ground
calibration before motion output is enabled.

## IMU receive path

The current IMU wiring uses USART2 on PD5/PD6. `PlatformUartDmaRx` is the shared
transport helper used by USART2 and the selected upper-computer UART; it owns the
DMA circular buffer, producer/consumer cursors and IRQ-to-task wakeup path, while
the protocol layer stays HAL-independent.

The Hiwonder 10-axis UART parser recognizes `55 55` report frames and `55 AF`
config frames. Checksum is the low 8 bits of the frame-wide sum. The IMU
service assumes the module is already configured for 921600, sends runtime
report settings at that fixed rate, and owns report parsing and latest snapshot
publication. The app currently requests 250 Hz active reporting with
`RETURNSET=0x1F`.

## Serial resource map

| Function | Peripheral | MCU pins | DMA/role |
| --- | --- | --- | --- |
| Upper-computer protocol (default) | USART3 | PB10 TX / PB11 RX | DMA1 Stream3 RX circular + Stream4 TX |
| Upper-computer protocol (standby) | UART8 | PE1 TX / PE0 RX | DMA1 Stream5 RX circular + Stream6 TX; no business traffic by default |
| IMU | USART2 | PD5 TX / PD6 RX | DMA1 Stream2 RX circular; TX only for configuration |
| Reserved extension | USART1 | PA9 TX / PA10 RX | Initialized without DMA or IRQ |

`APP_COMMUNICATION_UART` selects exactly one upper-computer transport at compile
time; RX, TX and completion callbacks all resolve through the same platform
binding. Both candidates remain configured for 921600 8N1, but an inactive UART
does not start a DMA transfer. The radar pass-through does not connect to the MCU.

## STM32H7 constraints

- The board clock source is the 25 MHz HSE. PLL1 generates 550 MHz SYSCLK and
  PLL2P generates a 32.25 MHz ADC clock, below the 50 MHz limit; the `.ioc` and generated clock code
  must be changed together.

- DMA1/2 cannot access DTCM. IMU and both selectable communication UART DMA
  buffers are explicitly placed in the `RAM_D2` `.dma_buffer` section.
- I-cache/D-cache 在 `MPU_Config()` 后启用；`RAM_D2` 的 32 KB 区域被单独配置为
  共享、不可缓存、禁止执行的 DMA 区，所有 `.dma_buffer*` 缓冲必须放在这里，
  因而 UART DMA 路径不需要逐次 clean/invalidate。
- Interrupts that call RTOS APIs use priorities numerically greater than or
  equal to `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (currently 5).
- HAL time uses TIM6; SysTick is reserved for FreeRTOS.
- TIM4 and TIM8 are dedicated to left/right AB Hall hardware encoder counting;
  neither timer enables a sampling interrupt.
- CRC is configured for CRC16-Modbus and owned by the communication task.
  Other tasks must not access the hardware CRC concurrently.
- I2C1 through I2C5 run at 400 kHz Fast-mode and use a recursive per-bus mutex with
  finite HAL timeouts. Blocking I2C access is task-context only. VL53L0X uses
  8-bit register addresses; VL53L1X uses 16-bit register addresses.

## Data path and DMA policy

- USART2 and the selected communication UART use 1024-byte circular RX DMA rings. The rings are aligned
  and placed in the MPU-marked, non-cacheable `RAM_D2` section, which is reachable
  by DMA1; DTCM is never used for DMA buffers. HT/TC/IDLE only advance producer
  cursors and wake the owner task. RX streams use HIGH DMA priority; the bounded
  communication TX stream remains LOW so command ingress wins arbitration.
- Protocol and IMU parsers consume one or two `ProtocolByteSpan`/IMU spans
  directly from the rings. They do not copy a complete frame; a consumer cursor
  advances only after checksum and callback processing succeed. Overrun recovery
  drops the oldest bytes instead of allowing the parser to read overwritten data.
- Protocol TYPE metadata uses a 256-entry read-only lookup table indexed directly
  by the 8-bit TYPE. This costs about 1 KB of Flash and removes the per-frame
  linear search for payload length and direction. IMU report length/mask metadata
  and the four ACC/GYRO range conversions use small read-only lookup tables as
  well; field-specific physical decoding remains a switch for clarity and bounds
  checking. The quadrature decoder already uses a 16-entry transition table.
- The selected communication UART TX uses its CubeMX DMA stream for bounded frame transmission. IMU TX is
  configuration-only and remains a short task-context transfer, because it is not
  on the 250 Hz receive path.
- MT6701 reads are fixed three-byte SPI transactions and ToF accesses are short
  synchronous ST API transactions protected by the I2C bus mutex. DMA setup would
  cost more than these transfers and would complicate bus ownership, so they do
  not use DMA until measured traffic justifies it. PWM duty changes use timer CCR
  writes; the timer generates the waveform in hardware without CPU bit-banging.
- The control path exchanges fixed-size latest snapshots and has no dynamic
  allocation or unbounded queue. The 250 Hz IMU path publishes its latest
  snapshot through two software slots: the writer fills the inactive slot and
  atomically flips the active index, while bounded reader reference counts stop
  a slot from being reused during a copy. Lower-rate encoder and ToF snapshots
  retain short priority-inheritance mutexes until measurement shows contention;
  they must not grow into blocking I/O critical sections.
- Hardware double-buffer mode is intentionally not layered on top of the UART
  ring: circular DMA plus HT/TC/IDLE gives the same two-half wakeup behavior while
  preserving one continuous address space for zero-copy spans. A second software
  TX buffer is unnecessary while a single communication task owns the bounded
  DMA transaction; adding a queue would only be justified after measured TX
  contention.
- DMA producer totals, UART pending-error bits and receive-started state cross
  ISR/task boundaries through C11 atomics with release/acquire ordering; `volatile`
  is not used as a synchronization primitive. Robot state/fault compound updates
  use a few-instruction PRIMASK critical section. A task-level spinlock is
  forbidden on this single-core preemptive target because a higher-priority task
  can preempt the lock owner and spin forever.

## ToF receive path

The ST PAL/ULD core is kept below model-specific device wrappers. `TofBoard`
owns the concrete five-sensor topology and `Obstacle` owns policy, health and
recovery. The current mapping is:

| Direction/model | Bus | Runtime address | XSHUT |
| --- | --- | --- | --- |
| Left-side VL53L0X | I2C5 PC11/PC10 | `0x29` | PD14 |
| Left-front VL53L0X | I2C2 PF1/PF0 | `0x29` | PG4 |
| Front-center VL53L1X | I2C4 PF14/PF15 | `0x29` | PD10 |
| Right-front VL53L0X | I2C1 PB6/PB7 | `0x29` | PG2 |
| Right-side VL53L0X | I2C3 PA8/PC9 | `0x29` | PD15 |

All XSHUT outputs are open-drain, power up low and require an external pull-up
to the sensor I/O voltage. Every device owns one I2C bus, so all four VL53L0X
devices and the VL53L1X remain at the default `0x29`; no runtime address
assignment is performed.

The obstacle task polls readiness every 10 ms. VL53L0X uses a 33 ms timing
budget; VL53L1X uses Long mode with a 33 ms budget and 40 ms inter-measurement
period. Each published snapshot includes initialization, validity, blocked and
unavailable masks plus distance, raw range status, status and measurement time.
Data older than 150 ms is unavailable. A completed optical-invalid measurement
is unavailable immediately and cannot reuse the preceding valid distance or
change the blocked hysteresis state.

Since config v11, initialization is owned by a separate Low-priority recovery
task (4096-byte stack), sharing background CPU time with the Low-priority ADC
task through the configured FreeRTOS time slicing. Main application task stacks
sum to about 17.5 KiB before kernel task stacks/control blocks; the RTOS heap
remains 32 KiB. Minimum free heap and stack high-water marks need bench checks.
The polling task alone owns runtime/policy/snapshot data. Per-device atomic
states OFFLINE -> QUEUED -> STARTING -> START_DONE -> RUNNING/OFFLINE transfer
board ownership. The poller skips an initializing device; a slow initialization
cannot hold the polling task. Startup allocation failure rolls back the worker.

The L1X wrapper uses a changed hardware count OR a witnessed ready
deassert/reassert cycle as progress. An ACK is followed by one readiness check;
no busy-wait is added. Equal distances and unchanged counts are acceptable
when a new ready cycle is observed. A stuck ready level with an unchanged
count cannot renew the sample. Failed reads, ACKs and polarity checks do not
publish measurements. This verifies device progress, not physical correctness
of the ranging value. See `tof_runtime_diagnostics.md` for regression evidence.

Three consecutive bus/API read errors shut down the affected sensor. Recovery
starts after 500 ms and exponentially backs off to 5 s. Left-front,
front-center and right-front use 50/51 mm stop/release thresholds; any of
these three being blocked globally inhibits motion. The two side-facing sensors
use 50/51 mm and remain directional snapshot information until a future
velocity gate can suppress only motion toward the blocked side. Any sensor
being unavailable inhibits all motion and raises the auto-recoverable
obstacle-sensor fault.

The same ToF snapshot can also be forwarded to ROS for costmaps or health
monitoring, but that is an additional publication path only; it never replaces
the MCU-side safety gate.

## USART3 receive framework

USART3 uses `HAL_UARTEx_ReceiveToIdle_DMA()` with a 1024-byte circular DMA
buffer. The DMA buffer is the ring buffer; interrupt callbacks do not copy
payload bytes. HT, TC and IDLE events only advance a monotonic producer cursor
and set a communication-task flag. The RX DMA half-transfer interrupt must stay
enabled because a full circular-buffer turn cannot be inferred from position 0
alone.

The communication task retains the consumer cursor at a candidate frame start
until the full frame is available. CRC can be calculated directly over one or
two ring spans, and a synchronous parser callback can consume two read-only
payload spans without copying. UART overrun or DMA errors trigger task-context
reception recovery.

The communication service is split into concrete responsibilities while keeping
one task and one latest-value command mailbox:

- `communication_rx.c` owns the USART3 DMA-ring source adapter, parser wake-up,
  overrun handling and UART recovery;
- `communication_command.c` owns sequence freshness, ACK/NACK, mode/estop/time
  sync and twist dispatch;
- `communication_parameters.c` owns the intentionally small runtime parameter
  registry and its protocol mapping;
- `communication_telemetry.c` owns snapshot reads, frame encoding and periodic
  telemetry scheduling;
- `communication.c` retains shared framing helpers, service initialization,
  protocol event accounting and the public `Communication_Start()` API.

The split is an internal translation-unit boundary only: task priority, parser
state, mailbox semantics and public communication APIs remain unchanged.

Parameter writes are intentionally narrow at this stage. Only command timeout
and telemetry periods are runtime-writable; geometry, direction and ToF
thresholds are read-only build-time configuration. There is no NVM backend yet,
so `SAVE` is rejected explicitly and never reported as persisted.

The checked-in parser still recognizes the withdrawn protocol's `AA 55` header,
128-byte payload limit and CRC16-Modbus framing so the DMA/ring/stream mechanics
remain regression-tested. Those fields, CRC choice and completion semantics are
not an active product protocol and must not be extended. The replacement
protocol must be reviewed before command dispatch, ACK/NACK, persistence or TX
state is added.

## Battery monitoring

The production App starts a Low-priority battery task with exclusive ADC2/ADC3
ownership through `platform_battery.c`. `battery_monitor.c` is HAL/RTOS independent
and owns per-channel 32-sample trimmed batches, provisional 3S voltage SOC,
alarm confirmation and recovery. Mutex snapshots separate sampling from telemetry;
ADC failures are retried independently and do not block the motor-control task.
Expired or invalid samples clear validity instead of reporting historical data as
healthy. Battery monitoring publishes ADC data; `charge_control.c` owns the PG6
policy and is updated by the High-priority App loop before actuator writes.
Fresh input, STANDBY and stopped actuators must remain qualified for 500 ms.
Loss of input, invalid samples or a motion request disables PG6; 50 ms of gate
RC settling is required before PWM or lift output. Core error/fault paths also
reset PG6 without RTOS calls. PF9/DC_EN and PD11/DC_SIG are power-key signals,
not docking signals. See [charging control](charging_control.md).
Configuration v13 introduced, and v15 retains, the separation of continuous raw ADC diagnostics from voltage/SOC used
for decisions and telemetry. The controller disables PG6 after 180 s of enabled
time. An atomic switching epoch brackets ADC conversions; any transition drops
the partial voltage batch. After at least 2 s disabled, two fresh trimmed batches
must agree within 20 mV with each spread <=50 mV. The accepted voltage/SOC and
measurement timestamp remain cached while charging, expire after 210 s, and are
invalidated on a battery ADC fault. This keeps coupled charge voltage out of SOC
and cutoff decisions without changing the wire interface. Raw input-voltage
protection and 50 ms actuator interlocks continue independently.
Configuration v16 extrapolates only the reported SOC from two consecutive charging-window baselines, for at most one interval and below 100%; measured voltage, measurement stamp, alarms and charge control remain unchanged.
A qualified disabled voltage >=12.55 V must remain fresh for 30 s to latch PG6
off; a frozen/unstable sample cannot extend that confirmation. Waiting 10 s without
qualified voltage keeps charging off until fresh evidence returns. Alarm confirmation
still requires three qualified batches. Valid input removal for 500 ms releases the RAM latch;
voltage relaxation alone cannot restart charging. This is an estimate, with no
charger-complete feedback or current measurement; telemetry state 3 expresses that distinction.
The 16-byte 0x84 frame is sent every 30 s, with explicit unknown current/temperature
and charge-state semantics. See [battery monitoring](battery_monitor.md) for the
voltage curve, flags, provisional alarm thresholds and pending bench calibration.

## Pending decisions

- physical DRV1/DRV2 left-right assignment and per-wheel direction inversion;
- measured RZ7889 start duty, zero-speed coast/brake policy and an
  MCU-independent emergency-stop implementation;
- physical encoder count validation, left/right sign inversion and whether the
  drive-board 12 PPR note means motor pole pairs or an already-geared pulse count;
- MT6701 left/right sign calibration and CRC/status stability on the new board;
- IMU USART2 fixed-921600 stability on the final harness;
- physical validation of XSHUT pull-up voltage, I2C rise time and the selected
  obstacle thresholds under the final sensor mounting;
- confirmation that the mechanical connector order is TOF2/3 left-front/right-front
  and TOF4/5 left-side/right-side; swapping installation only changes the board table;
- directional velocity limiting policy for left/right obstacle detections;
- whether ToF GPIO1 data-ready interrupts provide enough benefit over polling;
- external crystal frequency and acceptable clock tolerance;
- replacement host protocol. Image-fragment storage and ACK/NACK design remain
  frozen because the previous protocol document was withdrawn;
- final decision on whether `RAM_D2` will remain non-cacheable when D-cache is enabled;
- linker-script permission tightening is complete: Flash `.init_array` and
  `.fini_array` are explicitly read-only, so the formal ELF no longer contains an
  `RWE` LOAD segment.
