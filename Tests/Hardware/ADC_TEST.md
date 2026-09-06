# ADC 电压实机测试手册

这份手册只针对独立测试固件 `JINGFANG_adc_voltage_hw_test`。现场测试人员不需要理解正式底盘程序，只需要按下面步骤接线、编译、烧录、看串口。

## 1. 当前测试哪两路

### 电池电压

```text
电池正极 -- 100k -- PF13 -- 33k -- GND
```

- MCU 引脚：`PF13`
- ADC：`ADC2_INP2`
- ADC 分辨率：16 bit
- 原始满量程：`65535`
- 换算：`Vbat = Vpf13 × (100 + 33) / 33`

### 充电输入电压

硬件拓扑必须按下面理解，不要把两个电阻方向写反：

```text
充电 VCC -- 150k -- PF10 -- 33k -- GND
                    |
                  ADC采样点
```

- MCU 引脚：`PF10`
- ADC：`ADC3_INP6`
- ADC 分辨率：12 bit
- 原始满量程：`4095`
- 换算：`Vcharge = Vpf10 × (150 + 33) / 33`
- 分压反算倍率约为 `183 / 33 = 5.545`

**重要：PF13 和 PF10 的 raw 不能直接比较。** PF13 是 16 位 ADC，最大值约 65535；PF10 是 12 位 ADC，最大值约 4095。PF10 出现 `raw≈4000` 并不代表程序少了 4 位，而是 ADC3 本来就是 12 位。

当前换算统一按 `VDDA = 3.300 V` 计算。如果后面需要更高绝对精度，可以再接入 VREFINT 或实测 VDDA 校准。

## 2. 串口接线

ADC 测试日志统一使用 USART3：

```text
STM32 PB10 / USART3_TX -> USB转串口 RX
STM32 PB11 / USART3_RX -> USB转串口 TX（只看日志时可以不接）
STM32 GND             -> USB转串口 GND
```

串口助手参数：

```text
921600 baud
8 data bits
No parity
1 stop bit
No flow control
```

## 3. 编译

PowerShell 在仓库根目录执行：

```powershell
if (Test-Path .\build\Debug) { Remove-Item -Recurse -Force .\build\Debug }
cmake --preset Debug -DBUILD_HARDWARE_TEST_FIRMWARES=ON
cmake --build --preset Debug --target JINGFANG_adc_voltage_hw_test --parallel
```

生成文件：

```text
build/Debug/Tests/Hardware/JINGFANG_adc_voltage_hw_test.elf
build/Debug/Tests/Hardware/JINGFANG_adc_voltage_hw_test.hex
```

现场烧录优先使用 `.hex`。

## 4. 正常启动日志

烧录后 USART3 应先看到类似：

```text
[JINGFANG ADC voltage hardware test]
BAT: PF13=ADC2_INP2 16-bit divider=100k/33k
CHG: PF10=ADC3_INP6 12-bit divider=150k/33k
USART3 PB10_TX/PB11_RX 921600 8N1, VDDA assumed 3.300V
[OK] ADC2/ADC3 calibrated, start sampling
```

之后约每 500 ms 一行：

```text
ADC BAT PF13 raw=... avg=... iir=... spread=... V=... | CHG PF10 raw=... avg=... iir=... spread=... V=...
```

字段解释：

- `raw`：这一轮最后一次 ADC 原始值。
- `avg`：32 次采样去掉一个最大值和一个最小值后的平均值。
- `iir`：跨多轮继续平滑后的原始值，最终电压使用这个值换算。
- `spread`：这一轮最大 raw 减最小 raw，用来看噪声。
- `V`：按照各自 ADC 位宽、3.3 V 参考电压和真实电阻分压反算出来的分压前电压。

## 5. 怎么判断采样是否正确

### PF13 电池路

用万用表测电池输入电压，再和日志里的 `BAT ... V=` 对比。然后直接测 PF13 对 GND 的电压，理论上：

```text
Vpf13 = Vbat × 33 / 133
```

例如电池输入约 12.0 V，则 PF13 理论约：

```text
12.0 × 33 / 133 ≈ 2.98 V
```

### PF10 充电路

用万用表测充电 VCC，再和日志里的 `CHG ... V=` 对比。直接测 PF10 对 GND 的电压，理论上：

```text
Vpf10 = Vcharge × 33 / 183
```

例如充电输入 12.0 V，则 PF10 理论约：

```text
12.0 × 33 / 183 ≈ 2.16 V
```

如果万用表测 PF10 是约 2.16 V，但串口 raw 明显不符合约 `2.16 / 3.3 × 4095 ≈ 2680`，再查 ADC3 配置或焊接；不要先改分压公式。

## 6. 常见问题定位

### 串口完全没有输出

先查 USART3，不要先查 ADC：PB10 是否接到 USB 转串口 RX、是否共地、串口是否 921600 8N1。

### BAT 正常、CHG 一直为 0

优先查 PF10：

```text
充电 VCC 是否存在
150k 是否接在 VCC 到 PF10 之间
33k 是否接在 PF10 到 GND 之间
PF10 焊接/走线是否正确
```

然后万用表直接测 PF10 对 GND 电压。

### CHG raw 接近 4095

ADC3 已经接近 12 位满量程。先测 PF10 是否接近 3.3 V。不要把 4095 当成“只有 12 位所以程序错了”。

### spread 很大

先检查地线、分压电阻焊接、采样点是否悬空，以及充电电源本身是否有明显纹波。本测试已经使用较长 ADC 采样时间、32 点去极值平均和 IIR 滤波；如果 `spread` 仍然很大，更应该先查硬件。

## 7. 这版为什么不用旧 PF12 测试

之前独立 ADC 测试把电池采样脚写成了 PF12，因此那一版 `raw≈4100 / battery≈0.8V` 的数据不能用于判断真实电池电压。当前硬件定义已经修正为：

```text
PF13 = 电池电压 / ADC2_INP2
PF10 = 充电输入电压 / ADC3_INP6
```

旧目标 `JINGFANG_adc_pf12_hw_test` 不再作为可编译测试目标，现场统一使用 `JINGFANG_adc_voltage_hw_test`。
