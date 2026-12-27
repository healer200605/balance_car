/**
 * @file jia_motor.c
 * @brief 甲｜双路独立 TB6612 驱动 + 正交编码器测速 + 速度 PI(D)。
 *
 * 这是模块源码，不包含 main()，也不依赖任何阻塞延时。引脚候选与集成步骤
 * 见 jia_motor.h 和 docs/jia_motor_guide.md。所有硬件访问都通过 HAL/宏，
 * Core/Tests 下另有主机 mock 测试验证纯软件逻辑（不等同于实机验证）。
 */
#include "jia_motor.h"

#include <float.h>
#include <stddef.h>

/* ===================== 可集中修改的硬件映射 ===================== */
/* A 路是已经实物验证的现有接线；B 路 PA11/PB10/PB11 是待队友确认的候选。 */
#define JIA_MOTOR_GPIO_PORT             GPIOB
#define JIA_MOTOR_AIN1_PIN              GPIO_PIN_12
#define JIA_MOTOR_AIN2_PIN              GPIO_PIN_13
#define JIA_MOTOR_BIN1_PIN              GPIO_PIN_10
#define JIA_MOTOR_BIN2_PIN              GPIO_PIN_11
#define JIA_MOTOR_STBY_PIN              GPIO_PIN_14

#define JIA_MOTOR_A_PWM_TIM_CHANNEL     TIM_CHANNEL_1
#define JIA_MOTOR_B_PWM_TIM_CHANNEL     TIM_CHANNEL_4

/* ===================== 一、双路电机驱动状态 ===================== */

static TIM_HandleTypeDef *s_timer = NULL;
static uint8_t s_enabled = 0u;
static uint8_t s_duty_percent[JIA_MOTOR_CHANNEL_COUNT] = {0u, 0u};
static int16_t s_duty_permille[JIA_MOTOR_CHANNEL_COUNT] = {0, 0};
static jia_motor_dir_t s_direction[JIA_MOTOR_CHANNEL_COUNT] = {
    JIA_MOTOR_DIR_FORWARD, JIA_MOTOR_DIR_FORWARD
};

static uint8_t Jia_Motor_IsValidChannel(jia_motor_channel_t channel)
{
    return (channel == JIA_MOTOR_A || channel == JIA_MOTOR_B) ? 1u : 0u;
}

static uint16_t Jia_Motor_PercentToCompare(uint8_t percent)
{
    return (uint16_t)((uint32_t)percent * (JIA_MOTOR_COMPARE_MAX / 100u));
}

static void Jia_Motor_WriteDirectionHardware(jia_motor_channel_t channel,
                                              jia_motor_dir_t direction)
{
    const uint16_t in1_pin = (channel == JIA_MOTOR_A) ? JIA_MOTOR_AIN1_PIN
                                                       : JIA_MOTOR_BIN1_PIN;
    const uint16_t in2_pin = (channel == JIA_MOTOR_A) ? JIA_MOTOR_AIN2_PIN
                                                       : JIA_MOTOR_BIN2_PIN;

    if (direction == JIA_MOTOR_DIR_FORWARD)
    {
        /* IN1=1, IN2=0 */
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, in2_pin, GPIO_PIN_RESET);
    }
    else
    {
        /* IN1=0, IN2=1 */
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, in2_pin, GPIO_PIN_SET);
    }
}

static void Jia_Motor_ReleaseChannelDirection(jia_motor_channel_t channel)
{
    const uint16_t pins = (channel == JIA_MOTOR_A)
                        ? (uint16_t)(JIA_MOTOR_AIN1_PIN | JIA_MOTOR_AIN2_PIN)
                        : (uint16_t)(JIA_MOTOR_BIN1_PIN | JIA_MOTOR_BIN2_PIN);
    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, pins, GPIO_PIN_RESET);
}

static void Jia_Motor_ReleaseAllDirectionPins(void)
{
    Jia_Motor_ReleaseChannelDirection(JIA_MOTOR_A);
    Jia_Motor_ReleaseChannelDirection(JIA_MOTOR_B);
}

static uint32_t Jia_Motor_PwmChannel(jia_motor_channel_t channel)
{
    return (channel == JIA_MOTOR_A) ? JIA_MOTOR_A_PWM_TIM_CHANNEL
                                    : JIA_MOTOR_B_PWM_TIM_CHANNEL;
}

jia_motor_status_t Jia_Motor_Init(TIM_HandleTypeDef *htim)
{
    if ((htim == NULL) || (htim->Instance != TIM1))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    /* 重入也先回到安全状态，防止保留上一轮的任何输出命令。 */
    s_timer = NULL;
    s_enabled = 0u;
    s_duty_percent[JIA_MOTOR_A] = 0u;
    s_duty_percent[JIA_MOTOR_B] = 0u;
    s_duty_permille[JIA_MOTOR_A] = 0;
    s_duty_permille[JIA_MOTOR_B] = 0;
    s_direction[JIA_MOTOR_A] = JIA_MOTOR_DIR_FORWARD;
    s_direction[JIA_MOTOR_B] = JIA_MOTOR_DIR_FORWARD;

    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_STBY_PIN, GPIO_PIN_RESET);
    Jia_Motor_ReleaseAllDirectionPins();
    __HAL_TIM_SET_COMPARE(htim, JIA_MOTOR_A_PWM_TIM_CHANNEL, 0u);
    __HAL_TIM_SET_COMPARE(htim, JIA_MOTOR_B_PWM_TIM_CHANNEL, 0u);

    if (HAL_TIM_PWM_Start(htim, JIA_MOTOR_A_PWM_TIM_CHANNEL) != HAL_OK)
    {
        return JIA_MOTOR_ERR_TIMER;
    }
    if (HAL_TIM_PWM_Start(htim, JIA_MOTOR_B_PWM_TIM_CHANNEL) != HAL_OK)
    {
        (void)HAL_TIM_PWM_Stop(htim, JIA_MOTOR_A_PWM_TIM_CHANNEL);
        return JIA_MOTOR_ERR_TIMER;
    }

    /* TIM1 高级定时器：两路 PWM 都配置并启动后，才打开共同的主输出 MOE。 */
    __HAL_TIM_MOE_ENABLE(htim);
    s_timer = htim;
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Motor_SetSignedDuty(jia_motor_channel_t channel,
                                            int16_t duty_permille)
{
    uint16_t magnitude;
    int32_t value = (int32_t)duty_permille;

    if (!Jia_Motor_IsValidChannel(channel))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    if (s_timer == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }

    if (value > (int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE)
    {
        value = (int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE;
    }
    else if (value < -(int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE)
    {
        value = -(int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE;
    }

    magnitude = (uint16_t)((value >= 0) ? value : -value);
    if (value > 0)
    {
        s_direction[channel] = JIA_MOTOR_DIR_FORWARD;
        Jia_Motor_WriteDirectionHardware(channel, JIA_MOTOR_DIR_FORWARD);
    }
    else if (value < 0)
    {
        s_direction[channel] = JIA_MOTOR_DIR_REVERSE;
        Jia_Motor_WriteDirectionHardware(channel, JIA_MOTOR_DIR_REVERSE);
    }
    else
    {
        /* 命令 0：释放 IN1/IN2 为低，配合 PWM=0 令该通道停止输出。 */
        Jia_Motor_ReleaseChannelDirection(channel);
    }

    /* 千分比命令精确写入硬件 CCR；百分数只是旧接口的兼容摘要。 */
    s_duty_permille[channel] = (int16_t)value;
    s_duty_percent[channel] = (uint8_t)((magnitude + 5u) / 10u);
    __HAL_TIM_SET_COMPARE(s_timer, Jia_Motor_PwmChannel(channel), magnitude);
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Motor_SetChannelDirection(jia_motor_channel_t channel,
                                                  jia_motor_dir_t direction)
{
    if (!Jia_Motor_IsValidChannel(channel))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    if (s_timer == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (direction != JIA_MOTOR_DIR_FORWARD && direction != JIA_MOTOR_DIR_REVERSE)
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    s_direction[channel] = direction;
    if (s_duty_permille[channel] != 0)
    {
        int16_t magnitude = (s_duty_permille[channel] > 0)
                          ? s_duty_permille[channel]
                          : (int16_t)(-s_duty_permille[channel]);
        s_duty_permille[channel] = (direction == JIA_MOTOR_DIR_REVERSE)
                                  ? (int16_t)(-magnitude) : magnitude;
    }
    Jia_Motor_WriteDirectionHardware(channel, direction);
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Motor_SetChannelDutyPercent(jia_motor_channel_t channel,
                                                    uint8_t percent)
{
    if (!Jia_Motor_IsValidChannel(channel))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    if (s_timer == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }

    if (percent > JIA_MOTOR_MAX_DUTY_PERCENT)
    {
        percent = JIA_MOTOR_MAX_DUTY_PERCENT;
    }
    s_duty_percent[channel] = percent;
    if (percent == 0u)
    {
        s_duty_permille[channel] = 0;
        Jia_Motor_ReleaseChannelDirection(channel);
    }
    else
    {
        int16_t magnitude = (int16_t)((uint16_t)percent * 10u);
        s_duty_permille[channel] = (s_direction[channel] == JIA_MOTOR_DIR_REVERSE)
                                  ? (int16_t)(-magnitude) : magnitude;
        Jia_Motor_WriteDirectionHardware(channel, s_direction[channel]);
    }
    __HAL_TIM_SET_COMPARE(s_timer, Jia_Motor_PwmChannel(channel),
                          Jia_Motor_PercentToCompare(percent));
    return JIA_MOTOR_OK;
}

uint8_t Jia_Motor_GetChannelDutyPercent(jia_motor_channel_t channel)
{
    if (!Jia_Motor_IsValidChannel(channel) || s_timer == NULL)
    {
        return 0u;
    }
    return s_duty_percent[channel];
}

int16_t Jia_Motor_GetSignedDuty(jia_motor_channel_t channel)
{
    if (!Jia_Motor_IsValidChannel(channel) || s_timer == NULL)
    {
        return 0;
    }
    return s_duty_permille[channel];
}

void Jia_Motor_Enable(void)
{
    if (s_timer == NULL)
    {
        return;
    }
    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_STBY_PIN, GPIO_PIN_SET);
    s_enabled = 1u;
}

void Jia_Motor_Disable(void)
{
    if (s_timer == NULL)
    {
        return;
    }

    /* 先拉低共用 STBY，再清比较值和方向，确保两路都被关闭。 */
    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_STBY_PIN, GPIO_PIN_RESET);
    s_enabled = 0u;
    s_duty_percent[JIA_MOTOR_A] = 0u;
    s_duty_percent[JIA_MOTOR_B] = 0u;
    s_duty_permille[JIA_MOTOR_A] = 0;
    s_duty_permille[JIA_MOTOR_B] = 0;
    __HAL_TIM_SET_COMPARE(s_timer, JIA_MOTOR_A_PWM_TIM_CHANNEL, 0u);
    __HAL_TIM_SET_COMPARE(s_timer, JIA_MOTOR_B_PWM_TIM_CHANNEL, 0u);
    Jia_Motor_ReleaseAllDirectionPins();
    s_direction[JIA_MOTOR_A] = JIA_MOTOR_DIR_FORWARD;
    s_direction[JIA_MOTOR_B] = JIA_MOTOR_DIR_FORWARD;
}

uint8_t Jia_Motor_IsInitialized(void)
{
    return (s_timer != NULL) ? 1u : 0u;
}

uint8_t Jia_Motor_IsEnabled(void)
{
    return s_enabled;
}

/* ---------- 旧 A 通道接口的兼容包装 ---------- */

jia_motor_status_t Jia_Motor_SetDirection(jia_motor_dir_t direction)
{
    return Jia_Motor_SetChannelDirection(JIA_MOTOR_A, direction);
}

void Jia_Motor_SetDutyPercent(uint8_t percent)
{
    (void)Jia_Motor_SetChannelDutyPercent(JIA_MOTOR_A, percent);
}

uint8_t Jia_Motor_GetDutyPercent(void)
{
    return Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_A);
}

/* ===================== 二、编码器测速 ===================== */

static uint8_t Jia_Motor_IsFinite(float value)
{
    return ((value == value) && (value <= FLT_MAX) && (value >= -FLT_MAX)) ? 1u : 0u;
}

static uint8_t Jia_Encoder_IsValidTimer(const TIM_HandleTypeDef *htim)
{
    if ((htim == NULL) || (htim->Instance == NULL))
    {
        return 0u;
    }
    /* TIM1 已被 A/B PWM 占用；本板通用定时器中可作编码器接口的是 TIM2/3/4。 */
    return ((htim->Instance == TIM2) ||
            (htim->Instance == TIM3) ||
            (htim->Instance == TIM4)) ? 1u : 0u;
}

jia_motor_status_t Jia_Encoder_Init(jia_encoder_t *encoder,
                                     TIM_HandleTypeDef *htim,
                                     float counts_per_rev,
                                     uint32_t now_ms,
                                     uint8_t invert_direction)
{
    uint16_t initial_counter;

    if ((encoder == NULL) || !Jia_Encoder_IsValidTimer(htim) ||
        !Jia_Motor_IsFinite(counts_per_rev) || !(counts_per_rev > 0.0f))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    if (invert_direction > 1u)
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    encoder->initialized = 0u;
    encoder->htim = NULL;
    encoder->rpm = 0.0f;
    encoder->total_counts = 0;
    encoder->last_tick_ms = now_ms;
    encoder->last_dt_ms = 0u;
    encoder->last_counter = 0u;
    encoder->counts_per_rev = counts_per_rev;
    encoder->invert_direction = invert_direction;

    if (HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL) != HAL_OK)
    {
        return JIA_MOTOR_ERR_TIMER;
    }

    initial_counter = (uint16_t)__HAL_TIM_GET_COUNTER(htim);
    encoder->htim = htim;
    encoder->last_counter = initial_counter;
    encoder->initialized = 1u;
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Encoder_Update(jia_encoder_t *encoder, uint32_t now_ms)
{
    uint32_t dt_ms;
    uint16_t current_counter;
    int32_t delta;
    uint16_t raw_delta;

    if (encoder == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!encoder->initialized || encoder->htim == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsFinite(encoder->counts_per_rev) ||
        !(encoder->counts_per_rev > 0.0f))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    dt_ms = (uint32_t)(now_ms - encoder->last_tick_ms); /* 无符号减法处理回绕 */
    if (dt_ms == 0u)
    {
        /* 时间没有推进，无法算速度；不消费计数，累积到下一个有效周期。 */
        return JIA_MOTOR_OK;
    }

    current_counter = (uint16_t)__HAL_TIM_GET_COUNTER(encoder->htim);
    raw_delta = (uint16_t)(current_counter - encoder->last_counter);
    delta = (int32_t)(int16_t)raw_delta; /* 16 位二补码差值，处理 65535↔0 */
    if (encoder->invert_direction != 0u)
    {
        delta = -delta;
    }

    encoder->last_counter = current_counter;
    encoder->last_tick_ms = now_ms;
    encoder->last_dt_ms = dt_ms;
    encoder->total_counts += delta;
    encoder->rpm = ((float)delta * 60000.0f) /
                   (encoder->counts_per_rev * (float)dt_ms);
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Encoder_Reset(jia_encoder_t *encoder, uint32_t now_ms)
{
    if ((encoder == NULL) || !encoder->initialized || encoder->htim == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    encoder->total_counts = 0;
    encoder->rpm = 0.0f;
    encoder->last_tick_ms = now_ms;
    encoder->last_dt_ms = 0u;
    encoder->last_counter = (uint16_t)__HAL_TIM_GET_COUNTER(encoder->htim);
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Encoder_SetCountsPerRev(jia_encoder_t *encoder,
                                                float counts_per_rev)
{
    if (encoder == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!encoder->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsFinite(counts_per_rev) || !(counts_per_rev > 0.0f))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    encoder->counts_per_rev = counts_per_rev;
    return JIA_MOTOR_OK;
}

float Jia_Encoder_GetRPM(const jia_encoder_t *encoder)
{
    if ((encoder == NULL) || !encoder->initialized)
    {
        return 0.0f;
    }
    return encoder->rpm;
}

int32_t Jia_Encoder_GetTotalCounts(const jia_encoder_t *encoder)
{
    if ((encoder == NULL) || !encoder->initialized)
    {
        return 0;
    }
    return encoder->total_counts;
}

uint32_t Jia_Encoder_GetLastIntervalMs(const jia_encoder_t *encoder)
{
    if ((encoder == NULL) || !encoder->initialized)
    {
        return 0u;
    }
    return encoder->last_dt_ms;
}

/* ===================== 三、速度 PI(D) 与闭环 ===================== */

jia_motor_status_t Jia_SpeedPID_Init(jia_speed_pid_t *pid,
                                      float kp, float ki, float kd,
                                      float output_limit_percent)
{
    if ((pid == NULL) || !Jia_Motor_IsFinite(kp) || !Jia_Motor_IsFinite(ki) ||
        !Jia_Motor_IsFinite(kd) || !Jia_Motor_IsFinite(output_limit_percent) ||
        !(kp >= 0.0f) || !(ki >= 0.0f) || !(kd >= 0.0f) ||
        !(output_limit_percent > 0.0f) ||
        (output_limit_percent > (float)JIA_MOTOR_MAX_DUTY_PERCENT))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->output_limit_percent = output_limit_percent;
    pid->integral_percent = 0.0f;
    pid->prev_measurement_rpm = 0.0f;
    pid->output_percent = 0.0f;
    pid->has_previous = 0u;
    pid->initialized = 1u;
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_SpeedPID_InitInitial(jia_speed_pid_t *pid)
{
    return Jia_SpeedPID_Init(pid,
                             JIA_SPEED_PID_INITIAL_KP,
                             JIA_SPEED_PID_INITIAL_KI,
                             JIA_SPEED_PID_INITIAL_KD,
                             (float)JIA_MOTOR_MAX_DUTY_PERCENT);
}

jia_motor_status_t Jia_SpeedPID_Reset(jia_speed_pid_t *pid)
{
    if ((pid == NULL) || !pid->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    pid->integral_percent = 0.0f;
    pid->prev_measurement_rpm = 0.0f;
    pid->output_percent = 0.0f;
    pid->has_previous = 0u;
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_SpeedPID_Update(jia_speed_pid_t *pid,
                                        float target_rpm,
                                        float measured_rpm,
                                        float dt_seconds,
                                        float *output_percent)
{
    float error;
    float proportional;
    float derivative;
    float tentative_integral;
    float raw_output;
    float limited_output;

    if ((pid == NULL) || (output_percent == NULL))
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!pid->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsFinite(target_rpm) || !Jia_Motor_IsFinite(measured_rpm) ||
        !Jia_Motor_IsFinite(dt_seconds) || !(dt_seconds > 0.0f))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    error = target_rpm - measured_rpm;
    proportional = pid->kp * error;
    if (pid->has_previous != 0u)
    {
        /* 对测量值求导并取负：测量上升时产生制动/减小输出的趋势。 */
        derivative = -pid->kd *
                     ((measured_rpm - pid->prev_measurement_rpm) / dt_seconds);
    }
    else
    {
        derivative = 0.0f;
    }

    tentative_integral = pid->integral_percent +
                         pid->ki * error * dt_seconds;
    raw_output = proportional + tentative_integral + derivative;
    limited_output = raw_output;

    if (raw_output > pid->output_limit_percent)
    {
        limited_output = pid->output_limit_percent;
        /* 已正饱和：只允许会减小积分的负误差继续积分。 */
        if (error < 0.0f)
        {
            pid->integral_percent = tentative_integral;
        }
    }
    else if (raw_output < -pid->output_limit_percent)
    {
        limited_output = -pid->output_limit_percent;
        /* 已负饱和：只允许会减小积分的正误差继续积分。 */
        if (error > 0.0f)
        {
            pid->integral_percent = tentative_integral;
        }
    }
    else
    {
        pid->integral_percent = tentative_integral;
    }

    pid->prev_measurement_rpm = measured_rpm;
    pid->has_previous = 1u;
    pid->output_percent = limited_output;
    *output_percent = limited_output;
    return JIA_MOTOR_OK;
}

static int16_t Jia_Speed_PercentToPermille(float percent)
{
    float scaled = percent * 10.0f;
    int32_t rounded;

    if (scaled >= 0.0f)
    {
        rounded = (int32_t)(scaled + 0.5f);
    }
    else
    {
        rounded = (int32_t)(scaled - 0.5f);
    }
    if (rounded > (int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE)
    {
        rounded = (int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE;
    }
    else if (rounded < -(int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE)
    {
        rounded = -(int32_t)JIA_MOTOR_MAX_DUTY_PERMILLE;
    }
    return (int16_t)rounded;
}

jia_motor_status_t Jia_SpeedLoop_Init(jia_speed_loop_t *loop,
                                       jia_motor_channel_t channel,
                                       float kp, float ki, float kd)
{
    jia_motor_status_t status;

    if ((loop == NULL) || !Jia_Motor_IsValidChannel(channel))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    loop->initialized = 0u;
    status = Jia_SpeedPID_Init(&loop->pid, kp, ki, kd,
                               (float)JIA_MOTOR_MAX_DUTY_PERCENT);
    if (status != JIA_MOTOR_OK)
    {
        return status;
    }
    loop->channel = channel;
    loop->target_rpm = 0.0f;
    loop->initialized = 1u;
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_SpeedLoop_SetTargetRPM(jia_speed_loop_t *loop,
                                               float target_rpm)
{
    if ((loop == NULL) || !loop->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsFinite(target_rpm))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }
    loop->target_rpm = target_rpm;
    return JIA_MOTOR_OK;
}

float Jia_SpeedLoop_GetTargetRPM(const jia_speed_loop_t *loop)
{
    if ((loop == NULL) || !loop->initialized)
    {
        return 0.0f;
    }
    return loop->target_rpm;
}

jia_motor_status_t Jia_SpeedLoop_Update(jia_speed_loop_t *loop,
                                         float measured_rpm,
                                         float dt_seconds,
                                         int16_t *applied_duty_permille)
{
    jia_motor_status_t status;
    float output_percent;
    int16_t command;

    if (applied_duty_permille != NULL)
    {
        *applied_duty_permille = 0;
    }
    if ((loop == NULL) || (applied_duty_permille == NULL) ||
        !loop->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsInitialized() || !Jia_Motor_IsEnabled())
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }

    status = Jia_SpeedPID_Update(&loop->pid, loop->target_rpm, measured_rpm,
                                  dt_seconds, &output_percent);
    if (status != JIA_MOTOR_OK)
    {
        return status;
    }

    command = Jia_Speed_PercentToPermille(output_percent);
    status = Jia_Motor_SetSignedDuty(loop->channel, command);
    if (status == JIA_MOTOR_OK)
    {
        *applied_duty_permille = command;
    }
    return status;
}

jia_motor_status_t Jia_SpeedLoop_UpdateWithEncoder(jia_speed_loop_t *loop,
                                                    jia_encoder_t *encoder,
                                                    uint32_t now_ms,
                                                    int16_t *applied_duty_permille)
{
    jia_motor_status_t status;
    uint32_t dt_ms;

    if (applied_duty_permille != NULL)
    {
        *applied_duty_permille = 0;
    }
    if ((loop == NULL) || (encoder == NULL) ||
        (applied_duty_permille == NULL) || !loop->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsInitialized() || !Jia_Motor_IsEnabled())
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }

    status = Jia_Encoder_Update(encoder, now_ms);
    if (status != JIA_MOTOR_OK)
    {
        return status;
    }
    dt_ms = Jia_Encoder_GetLastIntervalMs(encoder);
    if (dt_ms == 0u)
    {
        /* 首次调用或时间未推进：只完成编码器初始化采样，不下发控制。 */
        *applied_duty_permille = Jia_Motor_GetSignedDuty(loop->channel);
        return JIA_MOTOR_OK;
    }
    return Jia_SpeedLoop_Update(loop, Jia_Encoder_GetRPM(encoder),
                                 (float)dt_ms / 1000.0f,
                                 applied_duty_permille);
}

jia_motor_status_t Jia_SpeedLoop_Stop(jia_speed_loop_t *loop,
                                       int16_t *applied_duty_permille)
{
    jia_motor_status_t status;

    if (applied_duty_permille != NULL)
    {
        *applied_duty_permille = 0;
    }
    if ((loop == NULL) || (applied_duty_permille == NULL) ||
        !loop->initialized)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    if (!Jia_Motor_IsInitialized())
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }
    loop->target_rpm = 0.0f;
    status = Jia_SpeedPID_Reset(&loop->pid);
    if (status != JIA_MOTOR_OK)
    {
        return status;
    }
    status = Jia_Motor_SetSignedDuty(loop->channel, 0);
    *applied_duty_permille = 0;
    return status;
}
