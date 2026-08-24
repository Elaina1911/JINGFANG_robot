# JINGFANG Robot 建图遥控固件

## 发布配置

- 硬件基线：2026-08-01 新板
- 构建目标：主线正式 App `JINGFANG_robot`
- 配置版本：`APP_CONFIG_VERSION=5`
- 轮速反馈：两路 AB 霍尔
- 上位机串口：USART3，PB10 TX / PB11 RX，921600，8N1
- IMU 串口：USART2，PD5 TX / PD6 RX，921600，8N1

## 建图调试策略

本版本允许未连接 IMU 和五路 ToF 时进行人工遥控建图：

```c
#define APP_IMU_HEALTH_BLOCKS_MOTION   false
#define APP_TOF_HEALTH_BLOCKS_MOTION   false
#define APP_TOF_OBSTACLE_BLOCKS_MOTION false
```

IMU/ToF 服务仍会运行，离线、无效和 ToF blocked 信息仍通过故障位与遥测上报，
但不会阻止进入 MANUAL/ACTIVE，也不会触发自动停车。上位机应以
`TELEM_BASE_STATE.motion_allowed` 和 `control_active` 判断当前输出状态，不能用
`active_faults != 0` 直接判定不可运动。

以下条件仍然强制阻止电机输出：

- 急停；
- 运动命令超过 250 ms 未刷新；
- AB 霍尔反馈失效或过期；
- 通信、调度、控制、硬件或内部故障；
- 未进入 MANUAL/ACTIVE，或没有合法的新鲜运动命令。

## 上电行为

上电不会自动转动。状态机从 STANDBY 启动，命令邮箱为禁用且 PWM 为停止状态。
遥控端应先发送零控制帧，再切换 MANUAL，并以 20~50 Hz 持续发送控制帧；松杆
立即发送零控制。链路停止刷新后固件会在 250 ms 内进入命令超时停机。

## 烧录文件

- `JINGFANG_robot_mapping_ab_hall.hex`：推荐使用 J-Link 或 STM32CubeProgrammer 烧录。
- `JINGFANG_robot_mapping_ab_hall.bin`：裸二进制，烧录地址 `0x08000000`。

首次带动力测试仍应架空车轮、使用限流电源并准备人工急停。由于该版本关闭了
ToF 自动停车，操作者需要对障碍物和人员安全负责。

## SHA-256

```text
6C886BD52E45B2F1E26CCB9579D32676A18BC2AEE4453076064A3A160BD13D8E  JINGFANG_robot_mapping_ab_hall.hex
0F3097518105462787960E4BA354303AA027FCCF6C4089526343EABB10611163  JINGFANG_robot_mapping_ab_hall.bin
```
