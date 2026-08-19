# JINGFANG Robot 正式固件

## 发布信息

- 硬件基线：2026-08-01 新板
- 构建目标：主线正式 App `JINGFANG_robot`
- 轮速反馈：默认两路 AB 霍尔
- 反馈切换宏：`Firmware/App/Inc/app_config.h` 中的 `APP_WHEEL_FEEDBACK_SOURCE`
- 当前运动输出门禁：`APP_MOTION_OUTPUT_ENABLED=1U`
- IMU：USART2，PD5/PD6，921600，8N1
- 编译验证：25/25 主机测试通过，正式固件构建通过

## 文件

- `JINGFANG_robot.hex`：推荐使用 J-Link / STM32CubeProgrammer 烧录
- `JINGFANG_robot.bin`：裸二进制，烧录地址为 `0x08000000`

## 反馈源切换

默认配置：

```c
#define APP_WHEEL_FEEDBACK_SOURCE APP_WHEEL_FEEDBACK_AB_HALL
```

切换到两路 MT6701：

```c
#define APP_WHEEL_FEEDBACK_SOURCE APP_WHEEL_FEEDBACK_MT6701
```

控制、轮速里程计和遥测会统一跟随该宏选择，不会混用两种反馈源。

## 上电安全

固件上电不会自动驱动电机。启动状态为 STANDBY，命令邮箱没有新鲜运动命令，
PWM 默认保持停止；只有收到合法命令、进入允许模式、反馈有效且 RobotState/ToF/急停
安全闸门全部通过后才会输出 PWM。

首次使用必须架空车轮、限流供电并保持急停可用。未连接 AB 霍尔、IMU 或 ToF 时，
故障与安全闸门会阻止运动输出。
