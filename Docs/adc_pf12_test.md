# PF12 电池 ADC 原始值实机测试

## 测试目的

JINGFANG_adc_pf12_hw_test 是独立硬件测试固件，读取 PF12 上 ADC1_INP6 的
16 位原始值，并按 100 kΩ/33 kΩ 分压换算电池端估算电压，通过 USART3 输出。
它不启动正式 App、底盘电机、升降杆、ToF、IMU 或上位机二进制协议。
本用例也不会执行与 ADC 无关的 I2C 总线注册、硬件 CRC 自检和机器人状态机
初始化，避免其他外设未连接或公共平台初始化异常时，在第一条 USART3 诊断信息
发出前进入静默 Panic。

## 接线

- 电池检测电路的分压输出：PF12。
- 检测电路地：开发板 GND。
- CH343 RX：PB10（USART3 TX）。
- CH343 TX：PB11（USART3 RX，本测试不需要接收，可不接）。
- CH343 GND：开发板 GND。

当前分压连接为：电池正极连接 100 kΩ，100 kΩ 下端连接 33 kΩ，33 kΩ
下端接 GND，PF12 连接两颗电阻的中点。因此：

~~~text
V_PF12 = V_BAT × 33 / (100 + 33) ≈ V_BAT × 0.24812
~~~

严禁将电池正极直接接到 PF12。若 VDDA 按 3.3 V 估算，该分压在电池电压
约 13.3 V 时达到 ADC 满量程。12.0 V 电池对应 PF12 约 2.98 V，理论原始值
约 59100；12.6 V 对应约 3.13 V，理论原始值约 62100。实际值会受到 VDDA、
电阻误差和 ADC 误差影响。

该分压对 12.6 V 尚可用，但距离 3.3 V 上限不远。必须确认电池最高电压和
尖峰不会使 PF12 超过芯片允许范围；若存在更高电压或明显瞬态，应增加余量
或保护电路。

串口助手配置为 921600, 8N1，关闭十六进制显示后查看 ASCII 文本。

## 编译

~~~powershell
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build build/Debug --target JINGFANG_adc_pf12_hw_test --parallel
~~~

生成文件：

~~~text
build/Debug/Tests/Hardware/JINGFANG_adc_pf12_hw_test.elf
build/Debug/Tests/Hardware/JINGFANG_adc_pf12_hw_test.hex
~~~

## 预期输出

固件约每 500 ms 输出一次结果。每轮先丢弃一个稳定样本，再采集 32 个有效
样本，去掉一个最大值和一个最小值后计算平均值；随后对各轮平均值执行一阶
IIR 滤波，新值权重为 1/8：

~~~text
[OK] PF12 ADC1_INP6 raw test, 16-bit, USART3 921600 8N1
ADC PF12 raw=32770 avg=32768 iir=32766 spread=12 battery=6.650V
~~~

raw 是本轮最后一次瞬时值，avg 是本轮去极值平均值，iir 是跨周期的一阶 IIR
输出，spread 是本轮最大值与最小值之差，battery 使用 iir 换算。IIR 首轮直接
采用 avg，后续按 `iir += (avg - iir) / 8` 更新，因此电池电压的真实阶跃变化
会平滑显示，而不会立刻跳到新值。原始值理论范围为 0~65535。电压换算按固定
VDDA=3.300 V 计算，因此打印值是估算值；VDDA 偏差和电阻误差会直接带来
电压误差。输入电压升高时，avg、iir 与换算电压都应总体增大；若原始值始终
为 0、始终接近 65535 或 spread 很大，应检查共地、分压输出和 PF12 接线。
