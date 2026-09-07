# JINGFANG Robot 主线 PID 裸板实测固件

## 发布配置

- 日期：2026-09-07
- 硬件基线：2026-08-01 新板
- 构建目标：主线正式 App `JINGFANG_robot`
- 配置版本：`APP_CONFIG_VERSION=8`
- 轮速反馈：两路 AB 霍尔
- 上位机串口：USART3，PB10 TX / PB11 RX，921600，8N1
- IMU 串口：USART2，PD5 TX / PD6 RX，921600，8N1
- 系统时钟：25 MHz HSE，550 MHz SYSCLK
- 电机 PWM：TIM2/TIM3，5 kHz
- 轮速 PI：`Kp=0.05`、`Ki=0.001`、`Kd=0`
- 起步/换向前馈：45% 占空比
- 运动命令超时：250 ms

## 本次改动

- 正式主线轮速控制参数与电机实机测试参数统一。
- 非零目标从停止起步或换向时注入 45% 起步前馈，再由增量式 PI 修正。
- 零速度目标主动清除累计输出，避免停车后因 PI 残留缓慢爬行。
- 增加起步、停车清零和换向行为的主机回归测试。

## 已验证范围

2026-09-07 使用 J-Link、CH343 和未连接电机/霍尔的裸板完成以下验证：

- USART3 接收命令、ACK 和遥测正常，连续命令无 CRC、序号或 DMA 错误。
- 发送零速度、切换 MANUAL、持续发送 `80 mm/s` 后，状态进入 ACTIVE/MANUAL。
- 左轮 PA6/TIM3_CH1 和右轮 PA3/TIM2_CH4 实际产生约 54.4% PWM；另外两路保持 0。
- TIM2/TIM3 的预分频、周期和通道使能寄存器正确，PWM 频率为 5 kHz。
- 发送零速度并切回 STANDBY 后，四路 CCR 寄存器均归零。
- 主机自动化测试 26/26 通过。

本次没有连接电机驱动功率级、电机和霍尔，因此不代表实际转向、负载能力和闭环
速度已经完成整车验证。首次带动力测试仍须架空车轮、限流供电并准备急停。

## 上电与控制要求

上电不会自动转动。系统从 STANDBY 启动，电机 PWM 为零。上位机应：

1. 先发送零速度命令；
2. 切换到 MANUAL；
3. 以 20~50 Hz 持续刷新速度命令；
4. 松杆时立即发送零速度。

单次速度命令超过 250 ms 未刷新会失效并触发停车。

## 烧录文件

- `JINGFANG_robot_main_ab_hall_usart3_pid.hex`：推荐使用 J-Link 或 STM32CubeProgrammer。
- `JINGFANG_robot_main_ab_hall_usart3_pid.bin`：裸二进制，烧录地址 `0x08000000`。

## SHA-256

```text
2B098215E635B963C99F5B36F303674B4DFEB45131FD9852B5AD1CBE0B7FDE80  JINGFANG_robot_main_ab_hall_usart3_pid.hex
C9FD8320AC38A211634A7499C49E67942CDAADE95B67C6A331BF4B40916E0D7A  JINGFANG_robot_main_ab_hall_usart3_pid.bin
```
