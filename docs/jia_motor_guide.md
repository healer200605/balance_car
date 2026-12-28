# 甲｜双路电机驱动、编码器测速与速度闭环使用说明

对应分支：`jia/motor-dual-encoder-closed-loop`（用途：双电机独立驱动 + 编码器测速 + 速度 PI 闭环）。
生产代码只有 `Core/Src/jia_motor.h` 与 `Core/Src/jia_motor.c`；`Core/Tests/` 是主机测试，不编进下板固件。本分支没有改 `main.c`、`PWM.ioc`、README 或乙/丙的文件，遵守仓库“每人只改自己的模块，集成由团队统一维护”的规矩。

## 1. 先说清楚：哪些已经过实物验证，哪些还只是代码

| 项目 | 当前证据 |
|---|---|
| A 通道开环转动 | **已实物验证**：PA8/TIM1_CH1→PWMA、**PB12→AIN1、PB13→AIN2、PB14→STBY**，套装 TB6612 的 A 输出带 MG310 轮子能转。最初根因是 PWMA 线误插到 PWMB，改正后成功。 |
| B 通道和第二个电机 | **已分别实物验证**：临时把 PA8/PWM 接到 PWMB、PB12/PB13 接到 BIN1/BIN2 后第二只轮子能转；把同一套信号再分给 A/B 后两轮可同方向一起开环转。 |
| 本分支双通道**独立**控制 | **未烧录、未上板验证**。PA11/PB10/PB11 是候选空闲脚；需要队友确认、接对线、烧录后按第 5 节逐项验收。 |
| 编码器计数与 RPM | **未接线、未实测**。MG310 霍尔正交编码器需确认输出电平、供电、两相线序、定时器通道、方向与每转计数。代码只通过主机模拟计数测试和交叉编译。 |
| 速度 PI 闭环 | **仅完成算法/软件接口与主机测试**。增量、限幅、抗饱和经过数值测试；默认增益是保守起步建议，**未在真实电机上调过参**，不保证稳定。 |
| 平衡/姿态/整车 | **不在本模块范围，未完成**。速度环输出占空比，姿态外环由乙负责；不要把“速度可闭环”理解成“车会自己站稳”。 |

## 2. 硬件资源表

| 信号 | STM32F103C8T6 引脚/外设 | TB6612 侧 | 状态 |
|---|---|---|---|
| A 路 PWM | PA8 / TIM1_CH1 | PWMA | 已实物通电验证的控制引脚 |
| A 路方向 1/2 | PB12 / PB13 | AIN1 / AIN2 | 同上；正逻辑时 IN1=1、IN2=0 |
| B 路 PWM | **PA11 / TIM1_CH4** | PWMB | **候选，未实机验证此独立映射** |
| B 路方向 1/2 | **PB10 / PB11** | BIN1 / BIN2 | **候选** |
| 两路共用待机 | PB14 | STBY | 低=两路关闭；高=允许输出 |
| A 电机功率输出 | — | AO1 / AO2 → A 轮 | 已点动 |
| B 电机功率输出 | — | BO1 / BO2 → B 轮 | 已点动（借用 A 控制信号时） |
| 编码器 A/B 相 | 由团队分配的 TIM2/TIM3/TIM4 正交输入 | MG310 霍尔编码器输出 | **尚未分配/接线**，模块通过 `TIM_HandleTypeDef` 参数接收 |
| 与丙/乙共用 | PA0 ADC、PA9/PA10 USART1 等见仓库 README | — | 本模块不初始化这些脚 |

PA11 兼作 USB_D−；PB10/PB11 也可能被别人计划使用。**接线前先让丙、乙确认 PA11/PB10/PB11 与所选两个编码器定时器输入脚都没被占用。** 已知固定占用 PA0、PA9、PA10、PA13/PA14(SWD)、A 路 PA8/PB12/13/14；乙 I²C 等仍以团队最终引脚表为准。若 B 路最终换脚，只改 `jia_motor.c` 顶部 GPIO/通道映射以及 CubeMX，调用 API 不变。

## 3. 两套最小 API

### 3.1 电机

```c
TIM_HandleTypeDef htim1;  /* 实际工程由 CubeMX 定义/初始化，不要重复定义 */

Jia_Motor_Init(&htim1);                       /* 两路清零、STBY低、启动CH1/CH4、开MOE */
Jia_Motor_SetSignedDuty(JIA_MOTOR_A, +300);  /* A：+30% 正转 */
Jia_Motor_SetSignedDuty(JIA_MOTOR_B, -150);  /* B：-15% 反转 */
Jia_Motor_Enable();                          /* STBY拉高：两路才真正输出 */
/* ... */
Jia_Motor_SetSignedDuty(JIA_MOTOR_A, 0);    /* A 停止：方向脚低、CCR=0 */
Jia_Motor_Disable();                         /* 急停：两路 STBY 低、命令清零 */
```

单位是千分比：±300 = ±30%，安全上限 ±600；超过会被接口自动夹到 ±600，不会输出更高。返回值 `jia_motor_status_t` 可区分参数错、未初始化、定时器启动失败。

- `Jia_Motor_Init()` **不会让电机转**：STBY 先低、方向和比较值先零；它假定 CubeMX 已把 GPIO 模式/时钟/TIM1 时基配好。
- `Jia_Motor_SetSignedDuty()` 是推荐接口，一个调用同时决定方向和占空比；正数 FORWARD（IN1=1,IN2=0）、负数 REVERSE、0 滑停。
- `Jia_Motor_Enable()` 只控制共用 STBY，不设占空比；`Disable()` 是两路共用急停。硬件只有一个 STBY，所以不能单独用 STBY 只关某一轮；只停一轮用该轮 SetSignedDuty(...,0)。
- 保留原来的 `Jia_Motor_SetDirection()`、`Jia_Motor_SetDutyPercent()`、`Jia_Motor_GetDutyPercent()`、`Enable/Disable/IsInitialized/IsEnabled` 为 A 路兼容接口；旧代码可继续编译。新增 `...Channel...` 函数显式按 A/B 操作。
- 高速带惯性时不要直接把 +300 写 -300；先把命令降 0，让轮子停/减速后再反向，除非以后明确验证过再生电流保护。

### 3.2 编码器

每个轮一个 `jia_encoder_t`，分别传入一个已经配成 Encoder Mode 的句柄（两轮不能共用同一个定时器计数器）。STM32F103C8 上本模块接受 TIM2/TIM3/TIM4，拒绝 TIM1（已用于电机 PWM）或空句柄。

```c
jia_encoder_t enc_left, enc_right;
TIM_HandleTypeDef htim3;  /* 例：TIM3 Encoder Mode；实际句柄/定时器由团队分 */
TIM_HandleTypeDef htim2;  /* 例：TIM2 重映射编码器等，须核对 PA15/PB3 与其他占用 */
uint32_t now = HAL_GetTick();

Jia_Encoder_Init(&enc_left, &htim3, 1040.0f, now, 0u);
Jia_Encoder_Init(&enc_right, &htim2, 1040.0f, now, 0u);
```

`1040.0f` 只是 MG310 资料推算的**候选**（13 PPR × 4 倍频 × 20 减速比）；网上另有 11 PPR→880，必须用手转输出轮整圈的实测计数替换，不能把占位当实机结果。

每隔周期调用：

```c
uint32_t sample_interval_ms = 10u; /* 例：定时器中断/scheduler 标志产生，不阻塞 */
/* 在固定周期任务里： */
Jia_Encoder_Update(&enc_left, now_ms);
Jia_Encoder_Update(&enc_right, now_ms);

float rpm_left  = Jia_Encoder_GetRPM(&enc_left);
float rpm_right = Jia_Encoder_GetRPM(&enc_right);
int32_t travel_counts = Jia_Encoder_GetTotalCounts(&enc_left);
```

更新公式：`RPM = Δcount × 60000 / (counts_per_rev × Δt_ms)`。硬件是16位计数器，读数差强转 `int16_t`，所以 65535↔0 回绕及反转负计数都按有符号处理；总计数 `int32_t` 累加。`now_ms` 无符号差处理毫秒回绕。同一时间戳重复调用不会重复消费计数或除零。首次 `Update`/`Δt=0` 只建立基线。
`Jia_Encoder_Reset()` 清总计数/RPM并从当前硬件 CNT 起算；`Jia_Encoder_SetCountsPerRev()` 可更正标定；`GetLastIntervalMs()` 给闭环算 dt。
若正占空比下令牌转向为“正”，但编码器 RPM 为负：断电后优先检查/对调编码器 A/B 相或电机线，软件也可在 Init 设 `invert_direction=1`；**不能带着反符号直接闭环**，否则变成正反馈飞车。编码器供电按模块要求（3.3V或电平转换），不要凭引脚图猜。

### 3.3 单轮速度闭环

```c
#include "jia_motor.h"

jia_encoder_t enc_a;
jia_speed_loop_t speed_a;
int16_t applied_permille = 0;

/* 先完成：电机 Init、编码器 Init、开环确认方向/RPM 符号、双轮架空。 */
if (Jia_Encoder_Init(&enc_a, &htim3, 实测每转计数, HAL_GetTick(), 0u) != JIA_MOTOR_OK) {
    Error_Handler();
}
if (Jia_SpeedLoop_Init(&speed_a, JIA_MOTOR_A,
                       JIA_SPEED_PID_INITIAL_KP, JIA_SPEED_PID_INITIAL_KI,
                       JIA_SPEED_PID_INITIAL_KD) != JIA_MOTOR_OK) {
    Error_Handler();
}
Jia_SpeedLoop_SetTargetRPM(&speed_a, 100.0f);
Jia_Motor_Enable();

/* 在每 10ms 的固定节拍调用一次（示意，不在 while 里用 HAL_Delay 阻塞）： */
if (Jia_SpeedLoop_UpdateWithEncoder(&speed_a, &enc_a, now_ms, &applied_permille) != JIA_MOTOR_OK) {
    Jia_Motor_Disable();
    /* 记录/处理故障 */
}
```

`Jia_SpeedLoop_UpdateWithEncoder` 做四件事：更新编码器→取有符号 RPM与有效 dt→PID→把占空比百分比换成千分比写入该路电机。也可拆开：`Jia_Encoder_Update` + `Jia_SpeedLoop_Update(loop, measured_rpm, dt_s, &applied)` 或直接用纯算法 `Jia_SpeedPID_Update`。
缺省初值 `kp=0.08 %/RPM, ki=0.20 %/(RPM·s), kd=0` 只是起步建议。PID 输出对称限幅 ±60%，采用条件抗饱和（正向饱和不再累积正误差，负向同理），可选 kd 对测量求导。`SpeedLoop_Update` 要求电机已初始化且 **STBY 已使能**，不会自己拉高 STBY，也不能替代急停策略。

## 4. CubeMX / 团队集成要求（本分支不改公共工程）

1. **TIM1**：PWM Generation CH1（PA8）＋ PWM Generation CH4（PA11），内部时钟，PSC=71，ARR=999，两个通道 PWM mode1、高有效。实际时钟当前是 HSI 8MHz、PLL关闭，所以约111Hz；若以后改时钟，频率/安全限幅要重算。CubeMX 的 GPIO 配置把 PA8、PA11 设 AF 推挽。
2. **方向/待机 GPIO**：PB10、PB11、PB12、PB13、PB14 全部推挽输出、无上下拉、低速即可；上电初值低。把它们放 `MX_GPIO_Init` 或由集成者在 `Jia_Motor_Init` 前配置好；本模块不调用 `HAL_GPIO_Init`/时钟使能，避免抢团队初始化权。
3. **两个编码器接口**：分别用剩余定时器（例如 TIM3 默认 PA6/PA7 为一组候选，另一组 TIM2 重映射到 PA15/PB3 或 TIM4 的可用引脚—具体必须核对乙的 I2C/其他占用与硬件可达性）。TIMx Combined Channels→Encoder Mode，Counter Mode不适用；PSC=0，ARR=65535（16位满量程），输入滤波/上拉按传感器输出，开启对应输入 GPIO。模块调用 `HAL_TIM_Encoder_Start(htim,TIM_CHANNEL_ALL)`，不负责改这些寄存器。不要同时把同一定时器给PWM。
4. **中断/时基**：速度环建议固定10ms控制节拍，由调度器/定时器标志提供；不要在控制回调里做屏幕刷新或长阻塞。`Jia_Motor_*`/PID 函数本身不阻塞，但不是线程/中断安全；同一组静态状态只在同一上下文调用，若10ms中断调用而主循环急停需由集成者关中断/置原子标志协调。
5. 工程 `main.c/.ioc` 是公共文件，本分支没动。合并时应由集成人把 CubeMX 配置、`#include "jia_motor.h"`、调用点合入；别把 `Core/Tests/mocks/stm32f1xx_hal.h` 加到固件 include 搜索路径。

## 5. 上板分阶段验收（本分支只做到编译/主机测试）

**所有轮子离地，电池旁有人可立即断电；改线先断电。未知信号先用限流。**

### 电机独立开环

1. 拆掉双轮同转的临时并线。A保持 PA8→PWMA、PB12→AIN1、PB13→AIN2；B改为独立候选 PA11→PWMB、PB10→BIN1、PB11→BIN2；PB14→STBY共用；A/B动力输出各接自己的电机。接线前队友确认引脚。
2. 烧录集成工程，先不使能/命令0：观察STBY低、两轮静止；如可测，量两路 VCC/VM/GND正常。
3. 只给A +300→观察只有A轮慢→快转；B命令保持0。只给B +300→只有B转、A停。再试A/B一快一慢、反向、归零、拉低STBY两轮立即关断。记录实际方向；需交换某轮方向时在 `Motor_SetSignedDuty` 调用层按“车前进为正”的接口统一，不要在闭环里各写一套。
4. 若B不转，先断电查 PA11 是否真的为 TIM1_CH4/PWMB 线、PB10/11是否到BIN脚、B输出/电机是否正确；用调试器读 CCR4/GPIO或万用表。不要直接套旧“共享信号”接线来判断独立固件。

### 编码器标定

1. 不使能电机，手动把某只车轮沿“正转”方向慢慢转一整圈（可做多圈取平均），读 `total_counts` 增量。每转有效计数=计数增量/圈数；正转计数应为正，逆转为负且绝对值接近。
2. 把实测值写入 `Jia_Encoder_Init(..., counts_per_rev, ...)`。定时器只负责硬件4倍频；如果实际不是4倍频/你的计数已经按输出轴一圈测过，不要再乘减速比/倍频，避免重复计算。
3. 架空给正占空比，读取RPM应正；否则断电对调编码器A/B相或Init设invert，确认正反转RPM符号后再闭环。

### 速度闭环起步

1. 先单轮架空，用实测每转计数、确认符号；从较低正目标（例如先以实际能稳定起转的低转速试验）和默认保守增益开始。第一次最好用可调限流电源/能立刻断电，手不要靠近轮子。
2. 观察能否稳定接近目标不持续振荡；若一直不到目标/嗡嗡响、剧烈抖动、飞车、过流，立刻Disable/断电，不要直接在车上调大增益。调参可在以后根据实测阶跃曲线做，本分支不声称默认参数已调好。
3. 两轮各自独立 `jia_speed_loop_t`、`jia_encoder_t`、各自定时器通道；分别确认单轮闭环，再同时给目标。速度环带宽/采样周期要与乙的姿态环协作，避免延时、饱和、积分竞争。
4. 只有速度闭环单轮/双轮实机通过后，才进入团队 IMU/姿态控制与落地上车；改配方/自制板后要从头复核供电、引脚、方向和限幅。

## 6. 测试与证据

- 主机（不需要板子）：
  `gcc -std=c11 -O2 -Wall -Wextra -Werror -I Core/Tests/mocks -I Core/Src Core/Src/jia_motor.c Core/Tests/mock_hal.c Core/Tests/test_jia_motor.c -lm -o jia_motor_tests`
  预期 `jia_motor host tests: 253 checks, 0 failures`。覆盖两路独立方向/比较值、60%夹紧、0命令释放方向、共用Disable、旧A接口兼容、编码器正反/65536回绕/时间戳回绕/反转符号、PI比例积分、条件抗饱和、微分、闭环→PWM。测试只证明软件逻辑。
- Cortex-M3交叉编译：Arm GNU Toolchain 15.3.1，`arm-none-eabi-gcc -mcpu=cortex-m3 -mthumb -std=gnu11 -O2 -Wall -Wextra -Werror` 对着本工作区实际 ST HAL 头文件编译 `jia_motor.c` 成功，无警告。未链接/烧录成整车镜像。

## 7. 函数速查

| 函数 | 用途 |
|---|---|
| `Jia_Motor_Init` | 安全初始化两路 PWM/方向/STBY，启动CH1+CH4并开MOE |
| `Jia_Motor_SetSignedDuty` | 推荐：带符号占空比，正转/反转/0滑停，±600限幅 |
| `Jia_Motor_SetChannelDirection/DutyPercent` | 分通道方向/百分比幅度，适合分步调试 |
| `Jia_Motor_GetSignedDuty/GetChannelDutyPercent` | 读取当前命令（写入硬件的软件副本，不是实测转速） |
| `Jia_Motor_Enable/Disable` | 共用STBY使能/急停关闭两路并清命令 |
| `Jia_Motor_SetDirection/SetDutyPercent/GetDutyPercent` | 原A路兼容包装 |
| `Jia_Encoder_Init` | 绑定已配编码器模式定时器、每转计数、方向、时间基线 |
| `Jia_Encoder_Update` | 增量读取+回绕处理+RPM计算 |
| `Jia_Encoder_Reset/SetCountsPerRev` | 清基线/重标定 |
| `Jia_Encoder_GetRPM/GetTotalCounts/GetLastIntervalMs` | 取带符号RPM/总计数/有效采样时间 |
| `Jia_SpeedPID_Init/InitInitial/Reset` | 初始化增益、起步建议初值、清积分/历史 |
| `Jia_SpeedPID_Update` | 纯速度PI(D)核心，供高级调用/单测 |
| `Jia_SpeedLoop_Init/SetTargetRPM/GetTargetRPM` | 每轮独立速度环上下文与目标 |
| `Jia_SpeedLoop_Update` | 由测得RPM+dt计算并驱动指定通道 |
| `Jia_SpeedLoop_UpdateWithEncoder` | 一站式编码器更新→PI→通道命令 |
| `Jia_SpeedLoop_Stop` | 该轮目标0、清PID并给该轮0命令，不动另一轮/STBY |

## 8. 明确未完成/未验证

- 本分支没有上板/烧录、没有硬件在环数据；默认PID增益未调，编码器每转计数未实测，B候选脚和编码器定时器脚未获队友最终确认。
- 未实现短接制动（IN1=IN2=1）的专门API；当前0命令是两方向脚低、CCR0的停止方式，STBY低才是共用强制待机/急停。若乙需要主动短路制动，需单独定义并实机确认真值表/电流。
- 未实现乙的姿态解算、平衡PID、OLED、倾倒保护，也未实现丙的供电/ADC/串口；速度闭环不能替代整车安全设计。
- `PWM.ioc`/`main.c` 未改，CubeMX 生成工程需要集成人按第4节配置，否则只拷本模块不会自动出现CH4 PWM或编码器计数。
