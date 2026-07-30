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
- `tof_board`: board wiring, XSHUT sequencing, dual-VL53L0X address assignment
  and per-sensor lifecycle.
- `Firmware/Services/obstacle`: freshness, hysteresis, recovery, snapshot
  publication and robot motion-inhibit integration.

The model wrappers accept a 7-bit address. The platform converts it to the
8-bit address format expected by STM32 HAL and the ST APIs. A valid sample has
`range_status == 0`; invalid measurements are still returned with their raw
status so the avoidance service can diagnose sunlight, sigma, signal, or wrap
failures instead of treating every failure as an obstacle.

## Hardware topology

- I2C1 (PB6/PB7), 400 kHz: left VL53L0X at `0x30`, XSHUT PC0; right
  VL53L0X at `0x31`, XSHUT PC1.
- I2C2 (PF1/PF0), 400 kHz: front VL53L1X at `0x29`, XSHUT PC2.
- XSHUT is configured open-drain, no internal pull-up and initial output low.
  Each line requires an external pull-up to the sensor I/O voltage.

Both VL53L0X devices power up at 7-bit address `0x29`. `tof_board` holds both in
shutdown and starts them one at a time before assigning `0x30` and `0x31`. The
VL53L0X ST address API is a direct register write and does not require
`VL53L0X_DataInit()` first. The isolated VL53L1X remains at `0x29`.

## Runtime policy

- VL53L0X timing budget: 33 ms.
- VL53L1X: Long mode, 33 ms timing budget, 40 ms inter-measurement.
- Obstacle task poll period: 10 ms; sample timeout: 150 ms.
- Front stop/release: 300/400 mm; left/right: 200/300 mm.
- Three consecutive bus/API read failures trigger XSHUT recovery.
- Recovery delay starts at 500 ms and exponentially backs off to 5 s.
- A completed invalid optical measurement is immediately unavailable. Its raw
  range status remains visible in the snapshot, but its distance cannot change
  obstacle hysteresis or borrow the preceding sample's valid timestamp.

## Hardware validation still required

- Pull-up resistance and sensor I/O voltage compatibility.
- I2C Fast-mode rise time and stable acknowledgement at `0x29/0x30/0x31`.
- Model ID, initialization, continuous ranging and raw range-status behavior.
- Threshold performance after final mechanical installation.
- Recovery after unplugging a sensor, bus errors, strong light and obstruction.
- Whether GPIO1 data-ready interrupts are needed; the current implementation
  intentionally uses polling.

`App_Run()` starts the obstacle service. Missing sensors do not panic the MCU:
the communication and system tasks keep running, while the obstacle service
raises a sensor fault and inhibits motion until all three sensors recover.
