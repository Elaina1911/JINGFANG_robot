# JINGFANG Robot 主线建图固件（USART3 / AB 霍尔 / ADC）

## 发布配置

- 日期：2026-09-06
- 硬件基线：2026-08-01 新板
- 构建目标：主线正式 App `JINGFANG_robot`
- 配置版本：`APP_CONFIG_VERSION=8`
- 轮速反馈：两路 AB 霍尔
- 上位机与测试串口：USART3，PB10 TX / PB11 RX，921600，8N1
- 备用通信口：UART8，PE1 TX / PE0 RX，921600，8N1；修改 `APP_COMMUNICATION_UART` 后重新编译
- IMU 串口：USART2，PD5 TX / PD6 RX，921600，8N1
- 系统时钟：外部 25 MHz HSE，PLL1 输出 550 MHz SYSCLK
- DMA 内存：RAM_D2 `0x30000000` 起始 32 KB，MPU 配置为共享、不可缓存、禁止执行
- ADC 内核时钟：PLL2P 输出 32.25 MHz
- 电池采样：PF13 / ADC2_INP2，100 kΩ / 33 kΩ 分压
- 充电检测：PF10 / ADC3_INP6，150 kΩ / 33 kΩ 分压
- 充电 MOS 使能：PG6，高电平导通，上电默认低电平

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

## 串口接线

- CH343 TX 接 PB11（MCU RX）
- CH343 RX 接 PB10（MCU TX）
- CH343 GND 与主控 GND 共地
- 串口助手选择 921600、8 数据位、无校验、1 停止位、无流控

## 烧录文件

- `JINGFANG_robot_main_ab_hall_usart3.hex`：推荐使用 J-Link 或 STM32CubeProgrammer。
- `JINGFANG_robot_main_ab_hall_usart3.bin`：裸二进制，烧录地址 `0x08000000`。

本固件依赖板上 25 MHz 晶振；HSE 不起振时系统会停在时钟初始化错误路径。
首次带动力测试仍应架空车轮、使用限流电源并准备人工急停。

## SHA-256

```text
2B58239222C38DC54551DE2EF014DF4BAC72D0D1555F0A837EFB42FC32E07C73  JINGFANG_robot_main_ab_hall_usart3.hex
BC3B20BF2B44491F00ABDD83FD0A599DE2F596CB644ABDFFA8CAEBF20C45FEF3  JINGFANG_robot_main_ab_hall_usart3.bin
```
