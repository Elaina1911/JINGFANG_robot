# 传感器实机测试固件

本目录提供可直接烧录到 STM32H7 的独立传感器测试固件。它们复用 CubeMX/HAL、FreeRTOS 和正式驱动，但不链接正式 `Firmware/App/Src/app.c`，不会启动上位机协议、底盘控制闭环或电机 PWM。每个固件只运行一种传感器测试，并通过 USART1 输出诊断文本。

## 构建

在工程根目录执行：

```powershell
$toolBin='D:/SIFLI/tools/tools/arm-none-eabi-gcc/14.2.1/bin'
$env:Path="$toolBin;$env:Path"

cmake -S . -B build-hardware-test -G Ninja `
  -DBUILD_HARDWARE_TEST_FIRMWARES=ON

cmake --build build-hardware-test `
  --target JINGFANG_encoder_hw_test `
            JINGFANG_mt6701_hw_test `
            JINGFANG_imu_hw_test `
            JINGFANG_tof_hw_test -j 8
```

生成文件位于构建目录的 `build-hardware-test/Tests/Hardware/`：

| 目标 | 用途 |
| --- | --- |
| `JINGFANG_encoder_hw_test.elf` | 两路 AB 霍尔编码器计数和测速 |
| `JINGFANG_mt6701_hw_test.elf` | 两路 MT6701 原始角度、CRC、位置和转速 |
| `JINGFANG_imu_hw_test.elf` | USART2 高速 IMU 接收和姿态输出 |
| `JINGFANG_tof_hw_test.elf` | 一路 VL53L1X 加两路 VL53L0X 的初始化、测距和安全状态 |

使用 STM32CubeProgrammer、ST-LINK 或项目现有下载工具烧录对应 ELF。测试目标与正式固件使用同一链接地址；下载前确认目标板型号和供电电压正确。当前 CMake 默认只生成 ELF，如现场工具需要 BIN/HEX，可在下载工具中直接由 ELF 转换，或后续增加统一 post-build 转换规则。

## 统一日志串口

- 观察串口：USART1，PB14 = TX、PB15 = RX。
- 参数：921600 baud，8 数据位、无校验、1 停止位（8N1）。
- 日志周期：100 ms；任务轮询周期：20 ms。
- 测试固件不会主动输出电机 PWM；仅 `Tests/MotorTest/JINGFANG_motor_test` 用于电机实机测试。

上电后应先看到：

```text
[JINGFANG hardware test] case=N
[OK] ... started
```

若初始化失败，会输出 `[ERR] ... start failed, check wiring/power`，随后仍停留在诊断循环，不伪报设备在线。

## AB 霍尔测试

目标：`JINGFANG_encoder_hw_test.elf`。

正式板级绑定为：

- 左轮：`DRV1_A = PC5`、`DRV1_B = PC4`。
- 右轮：`DRV2_A = PA5`、`DRV2_B = PA4`。
- TIM7 周期采样两路 GPIO。
- 配置为 13 极对、四倍频，即 52 counts/rev。

操作：断开电机动力或确保轮子悬空，手动缓慢转动左右轮，观察 `AB` 日志中的 `c`（累计计数）、`rpm`（milli-rpm）和 `e`（合法边沿数）。正负方向以当前 `app_config.h` 的方向反相配置为准；若方向与机械定义相反，只调整板级方向配置，不改解码器。

示例：

```text
AB t=1200 seq=12 L(c=104 rpm=19230 e=104) R(c=-98 rpm=-18100 e=98)
```

静止时转速应在停止超时后回到 0。持续出现计数跳变、`rpm` 抖动很大或计数不变，优先检查 A/B 相线、电平参考、上拉和共地。

## MT6701 测试

目标：`JINGFANG_mt6701_hw_test.elf`。

当前 SPI 资源：

- 左轮 MT6701：SPI4，SCK `PE2`、MISO `PE5`、MOSI `PE6`、CSN `PF5`。
- 右轮 MT6701：SPI1，SCK `PB3`、MISO `PG9`、MOSI `PD7`、CSN `PE4`。
- SSI 读取每次传输 3 字节，CSN 由驱动控制；SPI 超时 2 ms。

操作：先只连接一颗传感器也可以，未连接的一路应保持 `crc=0` 或不在 `mask` 中，不应影响另一轮。手动转动磁铁，观察 `raw` 是否在 0…16383 范围变化，`crc=1` 且 `pos/rpm` 连续变化。

示例：

```text
MT t=1200 seq=12 mask=0x00000003 L(raw=8123 crc=1 pos=8123 rpm=4510) R(raw=4032 crc=1 pos=4032 rpm=-2200)
```

`crc=0` 或 `mask` 清零时，先检查磁铁气隙、CSN 归属、SPI 三线方向和传感器供电；不要用错误 CRC 数据参与闭环。

## IMU 测试

目标：`JINGFANG_imu_hw_test.elf`。

- USART2：`PD5 = TX`、`PD6 = RX`，DMA1 Stream2 circular，目标 921600 baud。
- 预期主动上报：250 Hz，`RETURNSET=0x1F`。
- 服务先在 921600 探测；无有效帧时切换到模块出厂默认
  115200，写入 921600、250 Hz、`RETURNSET=0x1F`、主动上报和 SAVE，
  随后切回 921600 验证。运行数据链始终以 921600 为目标。
- 仅配置命令使用 USART2 TX，不在高频数据路径发送日志。

实板专用 IMU 接口的丝印是按外接模块信号命名，因此在接插件层按
同名连接：`IMU TX -> 板上 TX`、`IMU RX -> 板上 RX`。板内实际路由为：

```text
IMU TX -> 板上 TX -> PD6 / USART2_RX
IMU RX <- 板上 RX <- PD5 / USART2_TX
```

这与 MCU 引脚层的 UART 交叉原则一致；不能把接插件丝印误当成 MCU
TX/RX 方向。同时必须共地并确认模块供电电平。日志中的 `seq` 应
持续递增，`mask` 应出现有效姿态帧；`err(uart=..., dma=..., prov=.../...)`
用于定位串口错误、DMA 溢出和 provisioning 失败。

示例：

```text
IMU t=1200 seq=301 mask=0x0000001f rpy=1.25,-0.40,87.13 parse(ok=301 crc=0 len=0 drop=0) err(uart=0 dma=0 prov=0/0)
```

`parse` 用于区分物理链路和协议问题：`ok` 持续增加表示帧有效；
`crc/len/drop` 增加表示已收到字节，但校验、长度或帧头不匹配。

如果模块只在掉电重启后才应用新 BAUD，日志会保持无有效样本。
此时给 IMU 单独断电再上电，然后复位 STM32 重新验证 921600。

## 三路 ToF 测试

目标：`JINGFANG_tof_hw_test.elf`。

资源编排与实际硬件一致：

- 前方 VL53L1X：I2C2，SDA `PF0`、SCL `PF1`，XSHUT `PC2`。
- 左侧 VL53L0X：I2C1，SDA `PB7`、SCL `PB6`，XSHUT `PC0`，运行地址 `0x30`（7-bit）。
- 右侧 VL53L0X：I2C1，SDA `PB7`、SCL `PB6`，XSHUT `PC1`，运行地址 `0x31`（7-bit）。
- 两路 I2C 均配置为 400 kHz；L0 采用约 33 ms timing budget，L1 采用约 33 ms timing budget、40 ms inter-measurement。

启动时驱动先拉低三路 XSHUT，再逐路上电和分配 L0 地址，因此三路可以同时存在，不会把多个 ToF 错当成单个设备。操作时确认三路 XSHUT 均可控、I2C 有上拉、传感器共地。日志字段：`init` 为成功初始化位，`valid` 为最近有效测距位，`blocked` 为距离低于停止阈值，`unavailable` 为超时/恢复中的设备。

示例：

```text
ToF t=1200 seq=60 init=0x07 valid=0x07 blocked=0x00 unavailable=0x00 F=850mm L=430mm R=450mm status=0/0/0
```

当前安全阈值为：前方停止 300 mm、释放 400 mm；侧向停止 200 mm、释放 300 mm。测试固件只报告安全状态，不输出电机控制命令。

## 测试边界

没有实物时只能验证编译、链接和主机测试，不能证明传感器供电、电平、线序、磁铁安装或 EMI 条件正确。首次上板应按“单路、低速、悬空、串口观察”的顺序测试，确认日志稳定后再接入电机和闭环控制。硬件测试固件当前不会自动保存或修改传感器校准参数。
