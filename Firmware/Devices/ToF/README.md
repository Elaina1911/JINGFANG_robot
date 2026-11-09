# VL53L0X / VL53L1X ToF drivers

## Porting approach

The port follows the method in the referenced VL53L0X tutorial: keep ST's API
core and replace only the platform-dependent I2C and delay functions. The
tutorial uses software I2C on an older STM32. This project instead uses the
CubeMX-generated STM32H723 hardware I2C peripherals and HAL memory transfers.

- VL53L0X: ST PAL implementation 1.0.2 from the STSW-IMG005 API family.
- VL53L1X: ST Ultra Lite Driver 3.5.0 from the STSW-IMG009 API family.
- Upstream product pages:
  - <https://www.st.com/en/embedded-software/stsw-img005.html>
  - <https://www.st.com/en/embedded-software/stsw-img009.html>
- The imported ST files retain their BSD 3-clause license headers.
- Public mirrors were used to obtain the BSD-licensed source because automated
  downloads from the ST product pages require interactive license acceptance:
  - <https://github.com/usedbytes/VL53L0X_API>
  - <https://github.com/rneurink/VL53L1X_ULD>

The VL53L1X mirror stored the ST core as C++. It was restored to C; the only
C++-specific cast was replaced with an equivalent bit-preserving `memcpy`.
The original unbounded data-ready loop in `VL53L1X_SensorInit()` is now bounded
and propagates I2C errors so a missing or failed sensor cannot hang an RTOS task.

## Layering

- `VL53L0X/core` and `VL53L1X/core`: ST algorithms and register API.
- model `platform` directories: ST platform entry points adapted to this MCU.
- `Firmware/Platform/platform_i2c`: recursive per-bus mutex, finite HAL timeout,
  8/16-bit register transactions, and no I2C access from interrupt context.
- `ToF/Inc` and `ToF/Src`: model-specific initialization, continuous ranging,
  non-blocking sample reads, raw range status, and stop operations.
- `tof_board`: five-sensor board wiring, XSHUT sequencing, spatial binding and
  per-sensor lifecycle.
- `Firmware/Services/obstacle`: freshness, hysteresis, recovery, snapshot
  publication and robot motion-inhibit integration.

The model wrappers accept a 7-bit address. The platform converts it to the
8-bit address format expected by STM32 HAL and the ST APIs. A valid sample has
`range_status == 0`; invalid measurements are still returned with their raw
status so the avoidance service can diagnose sunlight, sigma, signal, or wrap
failures instead of treating every failure as an obstacle.

## Hardware topology

- I2C5 (PC11/PC10), 400 kHz: left-side VL53L0X at `0x29`, XSHUT PD14.
- I2C2 (PF1/PF0), 400 kHz: left-front VL53L0X at `0x29`, XSHUT PG4.
- I2C4 (PF14/PF15), 400 kHz: front-center VL53L1X at `0x29`, XSHUT PD10.
- I2C1 (PB6/PB7), 400 kHz: right-front VL53L0X at `0x29`, XSHUT PG2.
- I2C3 (PA8/PC9), 400 kHz: right-side VL53L0X at `0x29`, XSHUT PD15.
- XSHUT is configured open-drain, no internal pull-up and initial output low.
  Each line requires an external pull-up to the sensor I/O voltage.

Each sensor is on an independent I2C bus, so all five remain at the default
7-bit address `0x29`; no runtime address assignment is required.

## Runtime policy

- VL53L0X timing budget: 33 ms.
- VL53L1X: Long mode, 33 ms timing budget, 40 ms inter-measurement.
- Obstacle task poll period: 10 ms; sample timeout: 150 ms.
- All five sensors become blocked at `<=50 mm` and release at `>=51 mm`,
  which implements the requested strict `>50 mm` release boundary.
- Three consecutive bus/API read failures trigger XSHUT recovery.
- Continuous NOT_READY for the sample timeout (150 ms on main) also triggers
  per-sensor XSHUT recovery, including no first measurement after startup.
  Completed but invalid optical measurements do not trigger repeated resets.
- The L1X wrapper reads distance, range status and hardware StreamCount from
  the same 17-byte result block. The local ST result structure exposes byte 2
  (RESULT__STREAM_COUNT at 0x008B). A new result needs a changed count OR an
  observed ready deassert/reassert cycle. After ACK the wrapper checks ready
  once without delay; an idle poll can also observe deassertion. Repeated
  counters with ready stuck asserted return NOT_READY, so I2C success alone
  cannot refresh an old sample. Repeated counters with a confirmed ready
  cycle are accepted, including equal distances. A polarity-read error is
  propagated instead of being overwritten by a later successful GPIO read.
  A changed counter accepts identical distances and 8-bit wraparound; a failed
  read or interrupt acknowledgement does not commit a counter or a sample.
  Reinitialization clears the saved counter. UART 0x83 layout is unchanged.
- Recovery delay starts at 500 ms and exponentially backs off to 5 s.
- Blocking initialization runs in a separate Low-priority recovery task with
  a 4096-byte stack. The AboveNormal poller owns runtime and snapshots; atomic
  QUEUED/STARTING/START_DONE handoff prevents access to a device during init.
  The worker never modifies policy or publishes snapshots. Initialized and
  valid remain false until the poller consumes successful initialization.
  Other active sensors keep polling during a slow initialization. I2C reads
  still have bounded transaction waits; this is not a hard 10 ms guarantee.
- A completed invalid optical measurement is immediately unavailable. Its raw
  range status remains visible in the snapshot, but its distance cannot change
  obstacle hysteresis or borrow the preceding sample's valid timestamp.

## Hardware validation still required

StreamCount identifies new hardware results, not physical correctness. If the
counter advances while an internally incorrect distance stays constant, this
guard cannot prove a freeze. Equal distances or changing neighboring sensors
alone are not reset criteria: the five fields of view differ and static targets
are valid. See [ST UM2356](https://www.st.com/resource/en/user_manual/um2356-vl53l1x-api-user-manual-stmicroelectronics.pdf),
section 2.6, for the measurement counter semantics. Field reset/recovery and
any counter-still-advancing failure still require hardware observation.

Host regression `tof_l1x_freshness_test` runs the real L1X wrapper and ST result
decoder against register stubs, including ready asserted with frozen results,
equal distances with advancing counters, wraparound, optical status 4, failed
transfer/ACK/polarity errors, confirmed ready cycles with unchanged counters,
and fresh counter state after reinitialization. Service regression simulates
a 1 s initialization while the poller runs, checks healthy channels remain
fresh, and covers lifecycle handoff, thread-creation rollback and tick wrap.

- Pull-up resistance and sensor I/O voltage compatibility.
- I2C Fast-mode rise time and stable acknowledgement at `0x29` on all five buses.
- Model ID, initialization, continuous ranging and raw range-status behavior.
- Threshold performance after final mechanical installation.
- Recovery after unplugging a sensor, bus errors, strong light and obstruction.
- Whether GPIO1 data-ready interrupts are needed; the current implementation
  intentionally uses polling.

`App_Run()` starts the obstacle service. Missing sensors do not panic the MCU:
the communication and system tasks keep running, while the obstacle service
raises a sensor fault and inhibits motion until all five sensors recover.
