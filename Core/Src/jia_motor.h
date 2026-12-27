/**
 * @file jia_motor.h
 * @brief 甲｜双路独立 TB6612 电机驱动、双路编码器测速、速度 PI 闭环。
 *
 * ┌─────────────────────────────────────────────────────────────────────┐
 * │ 一、已确认的硬件事实与待确认的候选分配                              │
 * └─────────────────────────────────────────────────────────────────────┘
 * 已由用户实物验证：STM32F103C8T6 的现有单路控制固件把 PA8 的 PWM、
 * PB12=1、PB13=0、PB14=1 送给同一块 TB6612 时，单轮可以开环转动；
 * A、B 两路电机与功率通道分别点动成功，临时并联后两轮可同方向同转。
 *
 * 本模块的“双路独立”扩展（尚未烧录/上板验证）采用以下候选引脚：
 *   A：PA8  / TIM1_CH1 -> PWMA，PB12 -> AIN1，PB13 -> AIN2，AO1/AO2
 *   B：PA11 / TIM1_CH4 -> PWMB，PB10 -> BIN1，PB11 -> BIN2，BO1/BO2
 *   共用：PB14 -> STBY（低=两路一起关闭输出，高=允许输出）
 *
 * PA11 同时是 USB_D−；PB10/PB11/PA11 必须经丙、乙确认未被占用后才可接线。
 * 若最终引脚不同，本文件声明接口不变，在 jia_motor.c 顶部集中改引脚/通道表。
 *
 * TIM1 按时基 HSI 8 MHz、PSC=71、ARR=999 工作时，PWM 约 111.1 Hz。
 * 占空比内部用 0..1000 的“千分比”，本模块对外的兼容接口用 0..60%。
 * 所有 ±600 限幅都是针对 12 V 供电 + 额定 7.4 V 的电机的保护值；换硬件
 * 必须重新核算，不要在调用处自行放大。
 *
 * ┌─────────────────────────────────────────────────────────────────────┐
 * │ 二、模块边界与调用顺序                                              │
 * └─────────────────────────────────────────────────────────────────────┘
 * - 外设时钟/PWM 引脚 AF/GPIO 输出模式由团队 CubeMX 工程配置；本模块只接管
 *   电机方向/PWM 比较值/STBY，以及启动调用者已配置好的编码器定时器。
 *   CubeMX 所需设置见 docs/jia_motor_guide.md。
 * - 电机最小使用顺序：
 *       Jia_Motor_Init(&htim1);            // 安全：清零、STBY 低、不转
 *       Jia_Motor_SetSignedDuty(JIA_MOTOR_B, 150); // 只给 B 30% 正转命令
 *       Jia_Motor_Enable();                // 拉高共用 STBY，输出才真正出现
 *       ...
 *       Jia_Motor_Disable();               // 急停：两路同时关闭、清命令
 * - 速度闭环最小使用顺序（左轮/右轮各自一套编码器与 PID 结构）：
 *       1. 先开环确认轮子转、编码器 RPM 正负号与转向一致；
 *       2. Jia_Encoder_Init(&left_enc, &htim3, 实测每转计数, now_ms, 0/1);
 *       3. Jia_SpeedLoop_Init(&left_loop, JIA_MOTOR_A, kp, ki, kd);
 *       4. Jia_Motor_Enable(); Jia_SpeedLoop_SetTargetRPM(...);
 *       5. 每隔固定周期（建议 10 ms）调用
 *          Jia_SpeedLoop_UpdateWithEncoder(&left_loop, &left_enc, now_ms, &duty);
 *          另一轮同理；不要用阻塞延时假装固定周期。
 * - 控制环只计算“速度→带符号占空比”。姿态外环、整定参数和整车安全策略
 *   不属于本模块；不要把本模块当作已验证可上地奔跑的平衡控制器。
 */
#ifndef JIA_MOTOR_H
#define JIA_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ======================== 公共常量 ======================== */

/** TIM1 计数器 0..999：1% = 10 个比较计数。 */
#define JIA_MOTOR_COMPARE_MAX            1000u
/** 12 V 电池 + 7.4 V 额定电机时允许的最大占空比。 */
#define JIA_MOTOR_MAX_DUTY_PERCENT       60u
/** 有符号占空比接口的最大幅度，单位千分比。 */
#define JIA_MOTOR_MAX_DUTY_PERMILLE      ((int16_t)600)

/**
 * 速度 PI 的“起步整定初值”，不是经过本机实测的最优参数。
 * 单位：kp = %占空比/RPM，ki = %占空比/(RPM·s)，kd 默认 0。
 * 第一次实机必须：架空、限流/可立即断电、从低目标速度开始；如嗡嗡响、
 * 振荡、过冲或饱和，立刻降增益/断电。闭环本机尚未验证。
 */
#define JIA_SPEED_PID_INITIAL_KP         0.08f
#define JIA_SPEED_PID_INITIAL_KI         0.20f
#define JIA_SPEED_PID_INITIAL_KD         0.0f

/* ======================== 公共类型 ======================== */

/** A=PA8/PB12/PB13→AO1/AO2；B=候选 PA11/PB10/PB11→BO1/BO2。 */
typedef enum
{
    JIA_MOTOR_A = 0,
    JIA_MOTOR_B = 1,
    JIA_MOTOR_CHANNEL_COUNT = 2
} jia_motor_channel_t;

/** 逻辑方向；若实车“前进”与某轮相反，应在装配/接口约定中统一符号。 */
typedef enum
{
    JIA_MOTOR_DIR_FORWARD = 0,  /**< 正逻辑：IN1=1，IN2=0（与已实测 A 路一致）。 */
    JIA_MOTOR_DIR_REVERSE = 1   /**< 反逻辑：IN1=0，IN2=1。 */
} jia_motor_dir_t;

/** 模块统一返回码；不是 HAL_StatusTypeDef。 */
typedef enum
{
    JIA_MOTOR_OK = 0,
    JIA_MOTOR_ERR_ARGUMENT = 1,
    JIA_MOTOR_ERR_NOT_READY = 2,
    JIA_MOTOR_ERR_TIMER = 3
} jia_motor_status_t;

/* ======================== 一、双路电机驱动 ======================== */

/**
 * @brief 初始化两路 TB6612 控制；安全静止状态，不会直接转动。
 *
 * 要求：CubeMX 已把 TIM1_CH1(PA8) 与 TIM1_CH4(PA11) 配成 PWM，
 * PB10/PB11/PB12/PB13/PB14 配成推挽输出。函数会先拉低共用 STBY、清空
 * 两路方向脚和比较值，再启动两个 PWM 通道并打开高级定时器主输出 MOE。
 *
 * @param htim 已由 CubeMX 初始化的 TIM1 句柄，通常为 &htim1。
 * @return OK；参数不是 TIM1 返回 ERR_ARGUMENT；任一 PWM 通道启动失败返回
 *         ERR_TIMER（此时模块保持未初始化、STBY 低、比较值已清 0）。
 * @note 可重复调用复位软件状态；编码器/速度环不在此函数内初始化。
 */
jia_motor_status_t Jia_Motor_Init(TIM_HandleTypeDef *htim);

/**
 * @brief 带符号占空比：正=正转、负=反转、0=滑停（两方向脚低、比较值 0）。
 *
 * duty_permille 以 1/1000 为单位，例如 +300 = 30% 正转，-450 = 45% 反转。
 * 超过 ±600 自动限幅。改变符号等价于直接施加反向驱动电压，不自动软换向；
 * 大惯性/高速时由调用者先把命令降到 0，再换向。STBY 为低时仍会更新命令与
 * 比较值，但输出被硬件封住，直到 Enable；安全上电默认仍为 0。
 */
jia_motor_status_t Jia_Motor_SetSignedDuty(jia_motor_channel_t channel,
                                            int16_t duty_permille);

/** @brief 分别设置通道方向（不改变占空比幅度）；高速时不要直接切向。 */
jia_motor_status_t Jia_Motor_SetChannelDirection(jia_motor_channel_t channel,
                                                  jia_motor_dir_t direction);

/**
 * @brief 按百分比设置指定通道占空比幅度（0..100，内部限 60），方向沿用
 *        SetChannelDirection 或 SetSignedDuty 最近一次设定的方向。
 */
jia_motor_status_t Jia_Motor_SetChannelDutyPercent(jia_motor_channel_t channel,
                                                    uint8_t percent);

/** @return 已经限幅的正占空比幅度（0..60 %）；参数无效/未准备好返回 0。 */
uint8_t Jia_Motor_GetChannelDutyPercent(jia_motor_channel_t channel);

/** @return 最近一次施加的带符号命令，单位千分比（-600..+600）。 */
int16_t Jia_Motor_GetSignedDuty(jia_motor_channel_t channel);

/**
 * @brief 拉高两路共用的 STBY，允许输出。不会自动设置非零占空比或方向。
 *        初始化成功且命令非零时输出才出现；初始化失败调用无效。
 */
void Jia_Motor_Enable(void);

/**
 * @brief 急停/待机：立即拉低共用 STBY，清两路比较值、清命令、松方向脚。
 * @note 一次关闭 A、B 两路；安全恢复必须重新给方向和占空比再 Enable。
 */
void Jia_Motor_Disable(void);

/** @return 1=初始化成功；0=否。 */
uint8_t Jia_Motor_IsInitialized(void);

/** @return 1=STBY 已使能；0=待机或未初始化。 */
uint8_t Jia_Motor_IsEnabled(void);

/* ---- 原有单 A 路接口：保留为 A 通道兼容包装，不破坏已有调用者 ---- */
jia_motor_status_t Jia_Motor_SetDirection(jia_motor_dir_t direction);
void Jia_Motor_SetDutyPercent(uint8_t percent);
uint8_t Jia_Motor_GetDutyPercent(void);

/* ======================== 二、增量式正交编码器测速 ======================== */

/**
 * 每个车轮一个独立上下文；A、B 两轮必须分别用不同的硬件定时器。
 * CubeMX 应把对应定时器设为 Encoder Mode（TI1、TI2 正交），建议：
 *   Prescaler=0，Period=65535，Input Filter 由信号质量选（例 6），
 *   对应 GPIO 配浮空/上拉输入；硬件计数方向/电平须实测。
 *
 * 采样方法：固定周期读 16 位 CNT 的有符号差值，再累加到 32 位总计数。
 * int16_t 的差值自然处理 65535→0 回绕；定时器时钟与预分频不影响读数差。
 */
typedef struct
{
    TIM_HandleTypeDef *htim;     /**< 已设为编码器模式的 TIM2/TIM3/TIM4。 */
    float counts_per_rev;        /**< 车轮输出轴机械一圈的实测有符号计数。 */
    float rpm;                   /**< 最近一次 Update 得到的带符号 RPM。 */
    int32_t total_counts;        /**< 自 Init/Reset 起累加的有符号计数。 */
    uint32_t last_tick_ms;       /**< 上一次有效采样的毫秒时间戳。 */
    uint32_t last_dt_ms;         /**< 上一次有效采样的时间间隔（毫秒）。 */
    uint16_t last_counter;       /**< 上一次采样锁存的硬件计数器原始值。 */
    uint8_t invert_direction;    /**< 1=把计数取反以匹配“正占空比→正 RPM”。 */
    uint8_t initialized;         /**< 1=初始化成功。 */
} jia_encoder_t;

/**
 * @brief 启动一个已经由 CubeMX 配好的编码器接口并清软件状态。
 * @param counts_per_rev 手转车轮一整圈得到的有效计数，必须 >0。不能确定
 *        PPR/减速比时不要猜；MG310 常见估算 13×4×20=1040 或 11×4×20=880，
 *        两者只是估算，最终用实测值。
 * @param now_ms 当前毫秒时基（通常 HAL_GetTick()）。
 * @param invert_direction 1 取反计数符号。开环给正占空比时若 RPM 读数为负，
 *        在这里改 1（或硬件对调编码器 B 相），不能在闭环中带错符号硬跑。
 */
jia_motor_status_t Jia_Encoder_Init(jia_encoder_t *encoder,
                                     TIM_HandleTypeDef *htim,
                                     float counts_per_rev,
                                     uint32_t now_ms,
                                     uint8_t invert_direction);

/**
 * @brief 读取计数器、累加位移并更新带符号 RPM；
 *        RPM = Δcount × 60000 / (每转有效计数 × Δt_ms)。
 * @return OK；未初始化/空指针 NOT_READY；非法状态 ARGUMENT。
 * @note 同一结构不要在不同中断/主循环并发访问；now_ms 的 32 位无符号回绕
 *       已处理。Δt=0 时本次不消费计数，等下一次正时间差再算，避免除零。
 */
jia_motor_status_t Jia_Encoder_Update(jia_encoder_t *encoder, uint32_t now_ms);

/** @brief 清零累计计数、RPM，并以当前计数器/时间戳重新起算。 */
jia_motor_status_t Jia_Encoder_Reset(jia_encoder_t *encoder, uint32_t now_ms);

/** @brief 重新标定每转有效计数（必须 >0）；不清总计数/时间戳。 */
jia_motor_status_t Jia_Encoder_SetCountsPerRev(jia_encoder_t *encoder,
                                                float counts_per_rev);

/** @return 最近 RPM；空指针或未初始化返回 0。 */
float Jia_Encoder_GetRPM(const jia_encoder_t *encoder);
/** @return 自 Init/Reset 起的有符号累计计数；无效返回 0。 */
int32_t Jia_Encoder_GetTotalCounts(const jia_encoder_t *encoder);
/** @return 最近有效采样间隔毫秒；无效返回 0。 */
uint32_t Jia_Encoder_GetLastIntervalMs(const jia_encoder_t *encoder);

/* ======================== 三、速度 PI(D) 闭环 ======================== */

/**
 * 速度环上下文。误差 = target_rpm - measured_rpm；
 * 输出为带符号占空比百分比（正→电机正转）。积分项带条件抗饱和：
 * 正向饱和时不再累积正误差，反向饱和时不再累积负误差，避免起步积分爆表。
 * 微分默认0；若启用，采用“对测量值求导”的形式，目标突变不产生微分冲击。
 */
typedef struct
{
    float kp;                       /**< % / RPM */
    float ki;                       /**< % / (RPM·s) */
    float kd;                       /**< % / (RPM/s) */
    float output_limit_percent;     /**< 正输出限幅（1..60），负方向对称。 */
    float integral_percent;         /**< 积分项累计输出，单位 %。 */
    float prev_measurement_rpm;     /**< 上次测量，用于微分。 */
    float output_percent;           /**< 最近一次限幅后的控制输出，%。 */
    uint8_t has_previous;           /**< 是否有上次测量。 */
    uint8_t initialized;            /**< 1=初始化有效。 */
} jia_speed_pid_t;

/** @brief 初始化 PID 参数；kp/ki/kd ≥0，0<output_limit_percent≤60。 */
jia_motor_status_t Jia_SpeedPID_Init(jia_speed_pid_t *pid,
                                      float kp, float ki, float kd,
                                      float output_limit_percent);

/** @brief 用起步建议初值（0.08、0.20、0、60%）初始化，实机仍须整定。 */
jia_motor_status_t Jia_SpeedPID_InitInitial(jia_speed_pid_t *pid);

/** @brief 清积分、上次测量和输出，保留已设定的增益/限幅。 */
jia_motor_status_t Jia_SpeedPID_Reset(jia_speed_pid_t *pid);

/**
 * @brief 计算一次速度环输出。
 * @param dt_seconds 距上次有效调用的时间，必须 >0（如0.01表示10ms）。
 * @param output_percent 输出：限幅后的带符号占空比百分比，[-limit,+limit]。
 * @return OK；参数/时间非法返回 ERR_ARGUMENT；未初始化 NOT_READY。
 * @note 不访问硬件、不自动使能 STBY；应先确认电机初始化/编码器方向正确。
 */
jia_motor_status_t Jia_SpeedPID_Update(jia_speed_pid_t *pid,
                                        float target_rpm,
                                        float measured_rpm,
                                        float dt_seconds,
                                        float *output_percent);

/** 一路“电机通道 + 目标转速 + PID 状态”的便捷闭环上下文。 */
typedef struct
{
    jia_motor_channel_t channel;  /**< 输出绑定到哪一路电机。 */
    float target_rpm;             /**< 目标轮速，有符号 RPM。 */
    jia_speed_pid_t pid;          /**< 该轮独立的 PID 状态。 */
    uint8_t initialized;          /**< 1=该轮速度环准备好。 */
} jia_speed_loop_t;

/** @brief 给指定轮初始化独立速度环；不使能电机，目标初值0。 */
jia_motor_status_t Jia_SpeedLoop_Init(jia_speed_loop_t *loop,
                                       jia_motor_channel_t channel,
                                       float kp, float ki, float kd);

/** @brief 设置目标 RPM；与当前测量方向正负定义必须一致。 */
jia_motor_status_t Jia_SpeedLoop_SetTargetRPM(jia_speed_loop_t *loop,
                                               float target_rpm);
/** @return 当前目标 RPM；无效返回0。 */
float Jia_SpeedLoop_GetTargetRPM(const jia_speed_loop_t *loop);

/**
 * @brief 用给定测得 RPM 和周期推进一次速度环，并把结果写入对应电机通道。
 * @param applied_duty_permille 输出：实际写入的有符号千分比命令（限 ±600）。
 * @return 成功 OK；未初始化或电机未初始化/未使能返回 NOT_READY，且不驱动；
 *         参数/周期非法返回 ARGUMENT。
 * @note 输出百分比到千分比按0.1%分辨率四舍五入。电机被 Disable 时本函数
 *       不会自动 Enable，安全恢复由上层决定。该函数阻塞时间为0，但调用者
 *       仍需保证固定周期。所谓“闭环”只是本软件接口，实机稳定尚待验证。
 */
jia_motor_status_t Jia_SpeedLoop_Update(jia_speed_loop_t *loop,
                                         float measured_rpm,
                                         float dt_seconds,
                                         int16_t *applied_duty_permille);

/**
 * @brief 便捷闭环：先 Update 编码器，再用其 RPM 和有效时间间隔推进该轮 PID。
 * @note 首次/Δt=0 时只更新编码器，不改变电机命令；输出当前已施加命令。
 */
jia_motor_status_t Jia_SpeedLoop_UpdateWithEncoder(jia_speed_loop_t *loop,
                                                    jia_encoder_t *encoder,
                                                    uint32_t now_ms,
                                                    int16_t *applied_duty_permille);

/** @brief 将目标设0、清 PID 状态并给该通道发0命令；不改变 STBY。 */
jia_motor_status_t Jia_SpeedLoop_Stop(jia_speed_loop_t *loop,
                                       int16_t *applied_duty_permille);

#ifdef __cplusplus
}
#endif

#endif /* JIA_MOTOR_H */
