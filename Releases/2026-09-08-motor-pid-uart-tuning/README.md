# 电机 PID 串口调参固件

## 固件

`JINGFANG_motor_pid_uart_tuning.hex` 用于 RZ7889、左右 AB 霍尔和双轮轮速
PID 的离地调试，不是正式产品固件。烧录地址由 HEX 文件携带。

SHA-256：

```text
8ABD675931FA731C2972BF6755DC92AAEEC5839411EC91B58B6D85BF9DAB19DF  JINGFANG_motor_pid_uart_tuning.hex
```

## 安全行为

- 上电目标为 0 rpm，必须收到 `speed` 命令才启动；
- `stop` 立即把双轮目标和 PID 历史清零；
- 任一路编码器反馈无效、方向异常、超速或超时后，电机输出归零并进入
  `FALLBACK` 诊断状态，不进行开环续转；
- PID 输出绝对上限为 90%，闭环起步前馈为 45%；
- 左轮电机方向和左轮编码器反馈方向均采用当前实板确认后的反相配置。

第一次运行必须架空车轮、使用限流电源，并保证可以立即切断电机电源。

## 串口与命令

USART3：PB10/TX 接 CH343/RX，PB11/RX 接 CH343/TX，并共地。串口参数为
`921600, 8N1, 无流控`。发送 ASCII 命令并以回车或换行结束：

```text
help
show
stop
speed 15
speed 15 20
pid 500 10 0
```

本版使用 256 字节 ReceiveToIdle circular DMA 接收命令，已在 COM29 实板验证
单条命令和多条命令连续写入；启动时应看到 `[OK] USART3 command DMA ready`。

发送 `vofa on` 可切换为 VOFA+ `JustFloat` 四通道 50 Hz 波形，依次为左目标、
左实际、右目标、右实际，单位均为 rpm；发送 `vofa off` 恢复文本输出。波形模式
下仍可发送 `speed`、`pid` 和 `stop`，但为保证数据流纯净，不输出文本回显。

- `speed` 的范围为 -100..100 rpm；双参数依次为左轮、右轮；
- `pid` 依次为 Kp、Ki、Kd，输入范围均为 0..100000，实际增益为输入值除以
  10000；新参数仅在本次上电期间有效；
- 固件每 200 ms 输出目标转速、实测转速、占空比、AB 相位、累计计数和诊断
  位图。

建议从 `pid 500 0 0`、`speed 15` 开始，先调 Kp，再小幅增加 Ki；机械噪声较大
时保持 Kd 为 0。完整字段和诊断位说明见 `Tests/MotorTest/README.md` 与
`Tests/MotorTest/DIAGNOSIS.md`。
