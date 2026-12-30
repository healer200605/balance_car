# balance_car 平衡车

## 分工与文件
- healer（丙）：拓展板、ADC 电池电压采样、串口上报 → Core/Src/main.c（ADC/USART1 部分）
- 甲：电机驱动 PWM、方向、编码器、速度闭环 → Core/Src/jia_motor.c、Core/Src/jia_motor.h
- 乙：MPU6050 + OLED + 姿态解算/PID → Core/Src/MyI2C.c、OLED.c、OLED_Data.c、MPU6050.c、PID.c（头文件在 Core/Inc）

## 引脚分配表（最终版）
| 引脚 | 用途 | 使用者 |
|---|---|---|
| PA0 | ADC1_IN0，电池分压中点采样（R2=47K / R1=10K） | healer |
| PA9 | USART1_TX 串口发送 | healer |
| PA10 | USART1_RX 串口接收 | healer |
| PA8 | TIM1_CH1 → PWMA | 甲 |
| PA11 | TIM1_CH4 → PWMB | 甲 |
| PB12 | AIN1 | 甲 |
| PB13 | AIN2 | 甲 |
| PB14 | STBY（低=两路关闭） | 甲 |
| PB10 | BIN1（蓝牙模块已舍弃，此脚释放给电机） | 甲 |
| PB11 | BIN2（蓝牙模块已舍弃，此脚释放给电机） | 甲 |
| PB8 | I2C SCL（OLED + MPU6050 共用软件 I2C） | 乙 |
| PB9 | I2C SDA（OLED + MPU6050 共用软件 I2C） | 乙 |

## 整合约定
- 全车唯一主控：Core/Src/main.c；统一编译工程：MDK-ARM/UART_TEST.uvprojx（Keil MDK-ARM，ARM Compiler V6）
- 系统时钟 HSI 8 MHz；TIM1 作 PWM（PSC=0、ARR=999，8 kHz，占空比 0~1000 千分比）；不新增硬件定时器中断
- 主循环用 HAL_GetTick() 非阻塞调度：10 ms 姿态/PID + 电机软启动斜坡、50 ms 串口上报、200 ms OLED 刷新
- 自动点动测试占空比 250‰（25%），每 10 ms 递增 25‰、100 ms 软启动，限制堵转电流
- 上电默认 STBY 低、电机禁能；0.5 s 静止自校准后进入 `AUTO_MOTOR_TEST` 自动点动循环（A 2.2 s → 停 0.8 s → B 2.2 s → 停 0.8 s → A+B 2.2 s），轮子必须架空；串口发 `E`/`D`/`A`/`B`/`T` 会取消自动循环并接管，正式试车前把 `AUTO_MOTOR_TEST` 改为 `0`
- 两路电机独立驱动：`MOTOR_SHARE_CHANNEL_A = 0`（A=PA8/PB12/PB13，B=PA11/PB10/PB11，STBY=PB14）；只有 B 路未接线时才临时改为 `1`
- ADC 系数 `330` 显示 PA0 分压中点电压（12 V 输入约 V:2.10）；改成 `1881` 可显示真实电池电压

## 协作规矩
1. main 是稳定主干，禁止直接 push，一律走分支 + Pull Request
2. 分支命名：bing/adc、jia/motor、yi/imu
3. 每人只改自己的模块文件；main.c 和 .ioc 统一维护
4. 改之前先 Pull；提交信息写清谁改了什么
5. 禁止提交 .idea/、*.iml、*.uvoptx 和编译中间文件；禁止把 USB-TTL 的 5V 接到车上
6. 整合时 HAL_Delay(500) 和 OLED 刷屏不得阻塞直立环
