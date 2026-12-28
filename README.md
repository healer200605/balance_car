# balance_car 平衡车

## 分工与文件
- 丙：拓展板、ADC 电池电压采样、串口上报 → Core/Src/bing_adc.c/.h
- 甲：电机驱动 PWM、方向、编码器 → Core/Src/jia_motor.c/.h
- 乙：MPU6050 + OLED + 姿态解算/PID → Core/Src/yi_imu.c/.h

## 引脚分配表
| 引脚 | 用途 | 使用者 |
|---|---|---|
| PA0 | ADC 电池电压采样 | 丙 |
| PA9 | USART1_TX 串口发送 | 丙 |
| PA10 | USART1_RX 串口接收 | 丙 |
| PA8 | 电机控制（待甲补） | 甲 |
| PB12 | 电机控制（待甲补） | 甲 |
| PB13 | 电机控制（待甲补） | 甲 |
| PB14 | 电机控制（待甲补） | 甲 |
| PB10 PB11 | I2C SDA/SCL 等 | 乙 |
|PB8 PB9|OLED SDA/SCL|乙|

## 协作规矩
1. main 是稳定主干，禁止直接 push，一律走分支 + Pull Request
2. 分支命名：bing/adc、jia/motor、yi/imu
3. 每人只改自己的模块文件；main.c 和 .ioc 统一维护
4. 改之前先 Pull；提交信息写清谁改了什么
5. 禁止提交 .idea/ 和 *.iml；禁止把 USB-TTL 的 5V 接到车上
6. 整合时 HAL_Delay(500) 和 OLED 刷屏不得阻塞直立环
