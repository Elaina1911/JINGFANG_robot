# 升降杆 DRV3 独立实机测试

> [!NOTE]
> 所有测试固件的统一入口和通用编译、烧录步骤见
> [《实机测试与编译手册》](../../Docs/实机测试与编译手册.md)。本文保留升降杆
> 专项接线与动作说明。

该目录生成 `JINGFANG_lift_test`，不链接正式 App、底盘轮速 PID、编码器、
IMU、ToF 或通信服务，不会让左右轮动作。

## 接线与前置检查

- 升降杆两根电机线接原理图 DRV3 的两路功率输出，不接 PA0/PA1。
- PA1 是板内 `DRV3_FI`，PA0 是板内 `DRV3_BI`；独立测试固件把两脚重配为
  GPIO 推挽输出，升降杆不使用 PWM 调速。
- 电机电源、逻辑电源及主控必须共地；供电电压和电流能力必须符合升降杆规格。
- 升降杆内部自带行程端点保护，MCU 不连接外部限位或位置反馈；首次调试仍应
  准备断开电机电源，以便排查接线或驱动器异常。

可选串口诊断使用 USART3，921600-8-N-1：PB10 TX 接 CH343 RX，GND 共地；
本测试不接收串口命令，因此 PB11 可以不接。

## 预期动作

1. 上电后 coast 3 秒。
2. PA1/DRV3_FI 拉高、PA0/DRV3_BI 拉低，上升运行 32 秒。
3. FI/BI 双低，永久 coast，不下降、不自动重复。

2026-08-04 已实测确认：当前接线下 FI 高、BI 低对应上升。反向命令应使用
FI 低、BI 高；任何停止和异常路径都使用 FI/BI 双低。

## 编译

```powershell
cmake -S . -B build-lift-test -G Ninja `
  -DCMAKE_BUILD_TYPE=Debug `
  -DBUILD_LIFT_TEST_FIRMWARE=ON
cmake --build build-lift-test --target JINGFANG_lift_test -j
```

输出文件：

- `build-lift-test/Tests/LiftTest/JINGFANG_lift_test.elf`
- `build-lift-test/Tests/LiftTest/JINGFANG_lift_test.hex`
