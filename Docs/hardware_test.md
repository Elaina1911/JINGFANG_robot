# 传感器实机测试固件

本目录提供可直接烧录到 STM32H7 的独立硬件测试固件。它们复用 CubeMX/HAL、FreeRTOS 和正式驱动，但不链接正式 `Firmware/App/Src/app.c`，不会启动上位机协议、底盘控制闭环或电机 PWM。每个固件只运行一种传感器或串口测试，并通过 USART3 输出诊断文本。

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
            JINGFANG_tof_hw_test `
            JINGFANG_uart_stress_hw_test `
            JINGFANG_uart_text_hw_test `
            JINGFANG_adc_voltage_hw_test -j 8
```

生成文件位于构建目录的 `build-hardware-test/Tests/Hardware/`：

| 目标 | 用途 |
| --- | --- |
| `JINGFANG_encoder_hw_test.elf` | 两路 AB 霍尔编码器计数和测速 |
| `JINGFANG_mt6701_hw_test.elf` | 两路 MT6701 原始角度、CRC、位置和转速 |
| `JINGFANG_imu_hw_test.elf` | USART2 高速 IMU 接收和姿态输出 |
| `JINGFANG_tof_hw_test.elf` | 一路 VL53L1X 加两路 VL53L0X 的初始化、测距和安全状态 |
| `JINGFANG_uart_stress_hw_test.elf` | USART3 PB10/PB11 DMA 收发回环和压力统计 |
| `JINGFANG_uart_text_hw_test.elf` | USART3 可读 ASCII 文本发送和可选回环接收 |
| `JINGFANG_adc_voltage_hw_test.elf` | PG6 拉高导通充电 MOS，PF13 电池电压和 PF10 充电输入电压采样、滤波与换算 |

使用 STM32CubeProgrammer、J-Link、ST-LINK 或项目现有下载工具烧录对应 ELF/HEX。测试目标与正式固件使用同一链接地址；下载前确认目标板型号和供电电压正确。每个硬件测试目标在链接后都会同时生成同名 `.hex`，位于 `build-hardware-test/Tests/Hardware/`。

## 统一日志串口

- 观察串口：USART3，PB10 = TX、PB11 = RX。
- 参数：921600 baud，8 数据位、无校验、1 停止位（8N1）。
- 日志周期：100 ms；任务轮询周期：20 ms。
- 测试固件不会主动输出电机 PWM；仅 `Tests/MotorTest/JINGFANG_motor_test` 用于电机实机测试。

ADC 电压测试也通过统一的 USART3 输出日志，使用 `PB10 = TX`、
`PB11 = RX`、921600 baud、8N1。PF13/ADC2_INP2 和 PF10/ADC3_INP6 的
引脚、通道、分辨率和长采样时间都由 `JINGFANG_robot.ioc` 维护并由 CubeMX
生成，测试代码不再重复初始化 GPIO 或 ADC 外设。PG6 也由 CubeMX 配置为
`CHARGE_MOS_EN` 推挽输出并默认拉低；只有 ADC2/ADC3 校准成功后，测试任务才
把 PG6 拉高并在整个采样期间保持高电平。若任一路 ADC 校准失败，PG6 保持低电平。

USART3 压力测试是独立例外：它以 512 字节二进制 DMA 帧持续发送，每 2 s
暂停在安全窗口输出一行统计，因此不要用普通串口助手的文本回显功能替代原始
字节回显。

上电后应先看到：

```text
[JINGFANG hardware test] case=N
[OK] ... started
```

若初始化失败，会输出 `[ERR] ... start failed, check wiring/power`，随后仍停留在诊断循环，不伪报设备在线。

## AB 霍尔测试

目标：`JINGFANG_encoder_hw_test.elf`。

AB 霍尔测试使用与正式 App 默认配置相同的板级绑定：

- 左轮：`DRV1_A = PC5`、`DRV1_B = PC4`。
- 右轮：`DRV2_A = PC7`、`DRV2_B = PC6`。
- TIM7 周期采样两路 GPIO。
- 霍尔位于电机轴时按 12 极对、四倍频和 30:1 减速比配置，即 1440 wheel counts/rev。

操作：断开电机动力或确保轮子悬空，手动缓慢转动左右轮，观察 `AB` 日志中的 `c`（累计计数）、`rpm`（milli-rpm）和 `e`（合法边沿数）。正负方向以当前 `app_config.h` 的方向反相配置为准；若方向与机械定义相反，只调整板级方向配置，不改解码器。

示例：

```text
AB t=1200 seq=12 L(c=104 rpm=19230 e=104) R(c=-98 rpm=-18100 e=98)
```

静止时转速应在停止超时后回到 0。持续出现计数跳变、`rpm` 抖动很大或计数不变，优先检查 A/B 相线、电平参考、上拉和共地。

## MT6701 测试

目标：`JINGFANG_mt6701_hw_test.elf`。

当前 SPI 资源：

- 左轮 MT6701：SPI1，SCK `PA5`、MISO `PB4`、MOSI 不接、CSN `PA4`。
- 右轮 MT6701：SPI2，SCK `PA12`、MISO `PB14`、MOSI 不接、CSN `PA11`。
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
- IMU 模块已经手动固定为 921600；固件不再执行 115200 fallback、写配置或
  自动保存，收不到有效帧时直接报告故障，避免把链路留在错误波特率。
- 仅配置命令使用 USART2 TX，不在高频数据路径发送日志。

实板专用 IMU 接口的丝印是按外接模块信号命名，因此在接插件层按
同名连接：`IMU TX -> 板上 TX`、`IMU RX -> 板上 RX`。板内实际路由为：

```text
IMU TX -> 板上 TX -> PD6 / USART2_RX
IMU RX <- 板上 RX <- PD5 / USART2_TX
```

这与 MCU 引脚层的 UART 交叉原则一致；不能把接插件丝印误当成 MCU
TX/RX 方向。同时必须共地并确认模块供电电平。日志中的 `seq` 应
持续递增，`mask` 应出现有效姿态帧；`err(uart=..., dma=..., cfg=.../...)`
用于定位串口错误、DMA 溢出和运行时配置失败。

示例：

```text
IMU t=1200 seq=301 mask=0x0000001f rpy=1.25,-0.40,87.13 parse(ok=301 crc=0 len=0 drop=0) err(uart=0 dma=0 cfg=1/0)
```

`parse` 用于区分物理链路和协议问题：`ok` 持续增加表示帧有效；
`crc/len/drop` 增加表示已收到字节，但校验、长度或帧头不匹配。

如果没有有效样本，先确认模块已经独立配置为 921600，再检查共地和 TX/RX
接线；固件不会替模块修改波特率。

## USART3 收发压力测试

目标：`JINGFANG_uart_stress_hw_test.elf`（也可使用同名 `.hex`）。

USART3 的板级引脚为：

- PB10：USART3_TX
- PB11：USART3_RX
- 921600 baud、8N1、无硬件流控
- RX：DMA1_Stream3 circular，1024 字节 ring，位于 RAM_D2 非缓存区
- TX：DMA1_Stream4 normal，512 字节测试帧缓冲位于 RAM_D2 非缓存区

必须建立回显路径，二选一：

1. 板内物理回环：用跳线短接 `PB10(TX)` 与 `PB11(RX)`，并保持共地。
2. CH343/USB 串口回显：`CH343_TX -> PB11`、`CH343_RX <- PB10`、
   `GND -> GND`，PC 端程序收到任意字节后必须原样写回。CH343 只接收而不
   回显时，固件的 TX 统计会增加，但 RX 有效帧应保持为 0，这属于正常诊断结果。

串口助手本身通常只显示文本，不会原样回发二进制；因此看到乱码是预期的，
不能用文本窗口判断压力帧是否正确。921600 的理论有效吞吐约为 92.16 kB/s，
如果 PC 回显程序只能达到约 85 kB/s，主机 USB 缓冲会丢字节，固件会统计
CRC/重同步/序号错误，但这不等于 MCU DMA ring 溢出。无损验证优先使用板内
PB10-PB11 短接；使用 CH343 时应换原生高吞吐回显程序，或降低发送压力。

固件发送固定 512 字节帧，帧内包含 magic、版本、16 位序号、确定性 payload
和 CRC16-Modbus。接收侧直接从 DMA ring 的一个或两个 span 计算 CRC、检查
序号和 payload，不复制整帧。每 2 s 输出一行：

```text
UART t=2000 tx=350/179200B done=350 txfail=0 rx=350/179200B crc=0 fmt=0 resync=0 seq=0 pay=0 drop=0 err=0/0x00000000 rec=0/0 ring=512 stack=...B
```

重点观察：

- `tx` 与 `done` 是否持续增长且 `txfail=0`；
- 有回环时 `rx` 是否接近 `tx`，`crc/fmt/resync/seq/pay/drop` 是否保持 0；
- `err`、`rec` 是否持续增长；
- `ring` 峰值是否长期接近 1024，`stack` 是否持续有余量。

该测试不启动正式 `Communication_Start()`，不会解析上位机协议，也不会输出
电机 PWM。压力测试报告通过同一 USART3 发送，报告后会清理回环进来的文本，
所以报告间隙出现少量统计暂停是设计行为。

## USART3 ASCII 文本测试

目标：`JINGFANG_uart_text_hw_test.elf`。

该目标专门验证“串口助手能否看到正常文本”，不发送二进制压力帧，也不依赖
PC 端回显程序。USART3 当前为 PB10/TX、PB11/RX、921600 baud、8N1。

接 CH343 观察发送文本时，按 UART 信号方向交叉连接并共地：

```text
STM32 PB10 / USART3_TX  ->  CH343 RX
STM32 PB11 / USART3_RX  <-  CH343 TX（只观察发送时可以不接）
STM32 GND                --- CH343 GND
```

串口助手应设置为 `921600, 8, N, 1`，并选择 ASCII/文本显示。上电后每秒会看到
类似下面的完整行，行尾是 `CRLF`：

```text
UART_TEXT_READY PB10_TX/PB11_RX 921600 8N1 loopback_optional
UART_TEXT seq=0 hello=JINGFANG_ROBOT baud=921600
UART_TEXT seq=1 hello=JINGFANG_ROBOT baud=921600
UART_TEXT_REPORT t=2000 tx=2 fail=0 rx=0 valid=0 invalid=0 bytes=0 drop=0 err=0 rec=0/0 ring=0
```

如果将 PB10 与 PB11 直接短接，还可以同时验证 DMA circular RX 和文本行解析；
此时报告中的 `rx`、`valid` 应随发送行增加。只接 CH343 接收端而没有物理回环时，
`tx` 持续增长且 `rx=0` 是正常现象，不代表发送失败。`fail`、`err`、`drop` 或
`rec` 持续增加才表示发送超时、UART 错误、DMA 覆盖或恢复异常。

该测试使用阻塞式有限超时 TX，目的是隔离验证普通文本发送路径；正式通信的高吞吐
业务仍使用现有 DMA TX/RX 和零拷贝环形接收框架。测试固件不会启动上位机协议、
电机 PWM 或正式控制闭环。

## 五路 ToF 测试

目标：`JINGFANG_tof_hw_test.elf`。

资源编排与实际硬件一致：

- 中前 VL53L1X：TOF1/I2C4，SDA `PF15`、SCL `PF14`，XSHUT `PD10`。
- 左前 VL53L0X：TOF2/I2C2，SDA `PF0`、SCL `PF1`，XSHUT `PG4`。
- 右前 VL53L0X：TOF3/I2C1，SDA `PB7`、SCL `PB6`，XSHUT `PG2`。
- 左侧 VL53L0X：TOF4/I2C5，SDA `PC10`、SCL `PC11`，XSHUT `PD14`。
- 右侧 VL53L0X：TOF5/I2C3，SDA `PC9`、SCL `PA8`，XSHUT `PD15`。
- 五路 I2C 均配置为 400 kHz；每颗传感器独占总线并保留默认 7-bit 地址 `0x29`。

启动时驱动先拉低五路 XSHUT，再逐路上电初始化。操作时确认五路 XSHUT 均可控、每条 I2C 有上拉、传感器共地。日志从左到右使用 `LS/LF/FC/RF/RS` 表示左侧、左前、中前、右前、右侧；`init` 为成功初始化位，`valid` 为最近有效测距位，`blocked` 为距离低于停止阈值，`unavailable` 为超时/恢复中的设备。

示例：

```text
ToF t=1200 seq=60 init=0x1f valid=0x1f blocked=0x00 unavailable=0x00 LS=500 LF=850 FC=900 RF=820 RS=520 status=0/0/0/0/0
```

当前安全阈值为：左前/中前/右前停止 300 mm、释放 400 mm；左右正侧向停止 200 mm、释放 300 mm。前方三路任一路 blocked 都触发下位机前方运动禁止；正侧向 blocked 只进入快照供上位机使用。测试固件不输出电机控制命令。

## 测试边界

没有实物时只能验证编译、链接和主机测试，不能证明传感器供电、电平、线序、磁铁安装或 EMI 条件正确。首次上板应按“单路、低速、悬空、串口观察”的顺序测试，确认日志稳定后再接入电机和闭环控制。硬件测试固件当前不会自动保存或修改传感器校准参数。
