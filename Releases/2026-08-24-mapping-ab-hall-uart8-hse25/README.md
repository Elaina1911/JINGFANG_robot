# JINGFANG Robot 建图遥控固件（UART8 / 25 MHz HSE）

## 发布配置

- 日期：2026-08-24
- 硬件基线：2026-08-01 新板
- 构建目标：主线正式 App `JINGFANG_robot`
- 配置版本：`APP_CONFIG_VERSION=7`
- 轮速反馈：两路 AB 霍尔
- 上位机串口：UART8，PE1 TX / PE0 RX，921600，8N1
- 备用通信口：USART3，PB10 TX / PB11 RX，921600，8N1；修改 `APP_COMMUNICATION_UART` 后重新编译
- IMU 串口：USART2，PD5 TX / PD6 RX，921600，8N1
- 系统时钟：外部 25 MHz HSE，PLL1 输出 550 MHz SYSCLK
- DMA 内存：RAM_D2 `0x30000000` 起始 32 KB，MPU 配置为共享、不可缓存、禁止执行
- ADC 内核时钟：PLL2P 输出 32.25 MHz，不超过 STM32H723 的 50 MHz 上限
- ToF5：I2C3（PA8 SCL / PC9 SDA），XSHUT 使用 PD15

## 建图调试策略

该版本允许未连接 IMU 和五路 ToF 时进行人工遥控建图。传感器离线、无效和
ToF blocked 仍通过故障位与遥测上报，但不会阻止 MANUAL/ACTIVE，也不会触发
自动停车。急停、250 ms 控制命令超时、AB 霍尔反馈失效以及硬件/控制故障仍会
强制停止轮电机。

升降杆通过 `CMD_LIFT_CONTROL(0x16)` 控制，命令 TTL、急停和关键故障会强制
PA1/PA0 双低；换向时至少跨一个服务周期保持双低。

## 上电行为

上电不会自动转动。状态机从 STANDBY 启动，命令邮箱禁用，轮 PWM 和升降杆
输出均保持停止。遥控端应先发送零控制帧，再切换 MANUAL，并以 20~50 Hz 持续
刷新控制帧；松杆立即发送零控制。

## 烧录文件

- `JINGFANG_robot_mapping_ab_hall_uart8.hex`：推荐使用 J-Link 或 STM32CubeProgrammer。
- `JINGFANG_robot_mapping_ab_hall_uart8.bin`：裸二进制，烧录地址 `0x08000000`。

本固件依赖板上 25 MHz 晶振；HSE 不起振时系统会停在时钟初始化错误路径。
首次带动力测试仍应架空车轮、使用限流电源并准备人工急停。

## SHA-256

```text
8329CDA89FFA377944555ABC18F4A6AF01C1E9AE9500ACFE42CB463A982CF433  JINGFANG_robot_mapping_ab_hall_uart8.hex
6582C9F4155B9490530E77D1E273881F34770C242CF8C728BBBD1A7B1F54BFBB  JINGFANG_robot_mapping_ab_hall_uart8.bin
```
