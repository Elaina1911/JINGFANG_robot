# JINGFANG Robot 主线完整遥控固件

## 固件用途

本目录提供包含正式整机服务的主线固件，不是裁剪 IMU/编码器/ToF 的 V9 电机直驱
排障固件。上位机遥控、两路 AB 霍尔轮速闭环、IMU 接收与遥测、五路 ToF、升降杆、
电池/充电检测均使用正式 App 主链。

## 固定配置

- 硬件基线：2026-08-01 新板，25 MHz HSE，550 MHz SYSCLK
- 上位机通信：USART3，PB10/TX、PB11/RX，921600、8N1
- IMU：USART2，PD5/TX、PD6/RX，921600、8N1
- 轮速反馈：两路 AB 霍尔，12 极对、30:1 减速、AB 四倍频，1440 count/轮圈
- 电机 PWM：TIM2/TIM3，约 5 kHz
- 轮速 PI：Kp=0.05、Ki=0.001、Kd=0，起步/换向前馈 45%
- IMU/ToF 离线只诊断，不阻止人工遥控建图；急停、命令超时和关键硬件故障仍停车
- 上电状态为 STANDBY，命令邮箱无有效运动命令，电机和升降杆保持停止

## IMU 说明

正式 App 会创建 IMU 任务并启动 USART2 RX DMA circular、Idle/HT/TC 事件和 1024 B
环形缓冲解析。有效 IMU 报告通过 `TELEM_IMU(0x82)` 返回；收到有效帧后
`stamp_ms` 应持续增加，`status_flags` 应出现相应数据有效位。若字段始终为零，先确认
烧录文件名确实包含 `main_full`，不要使用 `fixed60_direct_no_timeout` V9 固件。

## 烧录文件

- `JINGFANG_robot_main_full_ab_hall_usart3_imu.hex`：推荐使用 J-Link 或
  STM32CubeProgrammer 烧录。
- `JINGFANG_robot_main_full_ab_hall_usart3_imu.bin`：裸二进制，起始地址
  `0x08000000`。

## SHA-256

```text
2A9A5D6C1CAE8588F083F8805FE9364824406470D26F06F4D71B745934CD69EC  JINGFANG_robot_main_full_ab_hall_usart3_imu.hex
AB970A59D167ECAEAF1971203FB8A6CA9A4261E5DEE669DCC99B01FBF49E8879  JINGFANG_robot_main_full_ab_hall_usart3_imu.bin
```

## 验证范围

- 主机自动化测试：27/27 通过，包括 IMU 服务、Hiwonder 协议、UART DMA ring、
  通信、状态机、编码器、轮速控制和电机输出测试。
- STM32 主线完整构建通过：Flash 154856 B、DTCMRAM 43960 B、RAM_D2 2144 B。
- 已在裸板验证命令超时后使用新零速帧恢复至 STANDBY，再以普通 ACTIVE 重新
  使能；无需在 ACTIVE 帧携带 CLEAR_FAULTS。
- 已验证 `TELEM_MOTOR_DIAG.sample_age_ms` 在并发快照更新时不再误报 65535 ms。
- 正式 App 接入真实 IMU 后，30 秒收到 1500 帧 `0x81`，状态位全部为 `0x7F`，
  CRC/长度错误为 0；60 秒、500 Hz 通信与 IMU 联合压力无 DMA overrun。
- IMU latest snapshot 使用软件双缓冲；USART3/USART2 RX 使用 RAM_D2 非缓存区中的
  DMA circular ring 和双 span 零拷贝解析。
- 本次未在连接全部外设的整车上重新进行组合实测，仍需进行带载运动和五路 ToF
  联调。
