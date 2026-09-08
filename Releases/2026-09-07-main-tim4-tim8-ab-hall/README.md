# `stable-2026-09-08` 主线 TIM4/TIM8 AB 霍尔稳定基线

## 引脚与定时器

- 左轮：PD12/TIM4_CH1=A，PD13/TIM4_CH2=B。
- 右轮：PC6/TIM8_CH1=A，PC7/TIM8_CH2=B。
- TIM4、TIM8：Encoder Mode TI12，输入滤波值 4，16 位自由运行计数。
- 左轮 PWM：PA6/PA7，TIM3；右轮 PWM：PA2/PA3，TIM2。
- 上位机串口：USART3，PB10 TX、PB11 RX，921600 8N1。

## 文件

- `JINGFANG_robot_main_tim4_tim8_ab_hall.hex`：完整主线 App，推荐烧录。
- `JINGFANG_robot_main_tim4_tim8_ab_hall.bin`：裸二进制，起始地址 0x08000000。
- `JINGFANG_encoder_tim4_tim8_hw_test.hex`：仅用于霍尔接线、方向和计数诊断。

## SHA-256

```text
F29E925E5EF4930B70136770FEE06FD1A30F026BFA2BB52F6F06003DBFB1BF6F  JINGFANG_robot_main_tim4_tim8_ab_hall.hex
E0703C38996C8C38A9D9CB46604F2EA67A122ED93AE023B2DA9F661B42FD88D0  JINGFANG_robot_main_tim4_tim8_ab_hall.bin
57836FE0534BC56764C88D18D03C684536A62316A52251D302271A995E4E8303  JINGFANG_encoder_tim4_tim8_hw_test.hex
```

## 验证状态

- STM32 正式固件及全部硬件测试目标编译通过。
- CubeMX CLI 成功加载 `.ioc` 并生成 TIM4/TIM8 Encoder Mode 配置。
- 固件主机自动化测试 27/27、串口诊断上位机自动化测试 27/27 通过。
- 实板确认 IMU、左右轮 AB 霍尔和 USART3 串口命令链均正常。
- 实板确认右轮前进为正、后退为负；左轮反馈方向已按实测结果启用软件反相。
- 左右轮方向只在编码器反馈层校正，未借此修改电机输出方向。
- 本基线未将尚未报告的 ToF、电池标定和整车带载项目标记为已验证。
