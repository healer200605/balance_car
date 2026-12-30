#ifndef JIA_MOTOR_H
#define JIA_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

#define JIA_MOTOR_COMPARE_MAX            1000u

#define JIA_MOTOR_MAX_DUTY_PERCENT       60u

#define JIA_MOTOR_MAX_DUTY_PERMILLE      ((int16_t)600)

#define JIA_SPEED_PID_INITIAL_KP         0.08f
#define JIA_SPEED_PID_INITIAL_KI         0.20f
#define JIA_SPEED_PID_INITIAL_KD         0.0f

typedef enum
{
    JIA_MOTOR_A = 0,
    JIA_MOTOR_B = 1,
    JIA_MOTOR_CHANNEL_COUNT = 2
} jia_motor_channel_t;

typedef enum
{
    JIA_MOTOR_DIR_FORWARD = 0,
    JIA_MOTOR_DIR_REVERSE = 1
} jia_motor_dir_t;

typedef enum
{
    JIA_MOTOR_OK = 0,
    JIA_MOTOR_ERR_ARGUMENT = 1,
    JIA_MOTOR_ERR_NOT_READY = 2,
    JIA_MOTOR_ERR_TIMER = 3
} jia_motor_status_t;

jia_motor_status_t Jia_Motor_Init(TIM_HandleTypeDef *htim);

jia_motor_status_t Jia_Motor_SetSignedDuty(jia_motor_channel_t channel,
                                            int16_t duty_permille);

jia_motor_status_t Jia_Motor_SetChannelDirection(jia_motor_channel_t channel,
                                                  jia_motor_dir_t direction);

jia_motor_status_t Jia_Motor_SetChannelDutyPercent(jia_motor_channel_t channel,
                                                    uint8_t percent);

uint8_t Jia_Motor_GetChannelDutyPercent(jia_motor_channel_t channel);

int16_t Jia_Motor_GetSignedDuty(jia_motor_channel_t channel);

void Jia_Motor_Enable(void);

void Jia_Motor_Disable(void);

uint8_t Jia_Motor_IsInitialized(void);

uint8_t Jia_Motor_IsEnabled(void);

jia_motor_status_t Jia_Motor_SetDirection(jia_motor_dir_t direction);
void Jia_Motor_SetDutyPercent(uint8_t percent);
uint8_t Jia_Motor_GetDutyPercent(void);

typedef struct
{
    TIM_HandleTypeDef *htim;
    float counts_per_rev;
    float rpm;
    int32_t total_counts;
    uint32_t last_tick_ms;
    uint32_t last_dt_ms;
    uint16_t last_counter;
    uint8_t invert_direction;
    uint8_t initialized;
} jia_encoder_t;

jia_motor_status_t Jia_Encoder_Init(jia_encoder_t *encoder,
                                     TIM_HandleTypeDef *htim,
                                     float counts_per_rev,
                                     uint32_t now_ms,
                                     uint8_t invert_direction);

jia_motor_status_t Jia_Encoder_Update(jia_encoder_t *encoder, uint32_t now_ms);

jia_motor_status_t Jia_Encoder_Reset(jia_encoder_t *encoder, uint32_t now_ms);

jia_motor_status_t Jia_Encoder_SetCountsPerRev(jia_encoder_t *encoder,
                                                float counts_per_rev);

float Jia_Encoder_GetRPM(const jia_encoder_t *encoder);

int32_t Jia_Encoder_GetTotalCounts(const jia_encoder_t *encoder);

uint32_t Jia_Encoder_GetLastIntervalMs(const jia_encoder_t *encoder);

typedef struct
{
    float kp;
    float ki;
    float kd;
    float output_limit_percent;
    float integral_percent;
    float prev_measurement_rpm;
    float output_percent;
    uint8_t has_previous;
    uint8_t initialized;
} jia_speed_pid_t;

jia_motor_status_t Jia_SpeedPID_Init(jia_speed_pid_t *pid,
                                      float kp, float ki, float kd,
                                      float output_limit_percent);

jia_motor_status_t Jia_SpeedPID_InitInitial(jia_speed_pid_t *pid);

jia_motor_status_t Jia_SpeedPID_Reset(jia_speed_pid_t *pid);

jia_motor_status_t Jia_SpeedPID_Update(jia_speed_pid_t *pid,
                                        float target_rpm,
                                        float measured_rpm,
                                        float dt_seconds,
                                        float *output_percent);

typedef struct
{
    jia_motor_channel_t channel;
    float target_rpm;
    jia_speed_pid_t pid;
    uint8_t initialized;
} jia_speed_loop_t;

jia_motor_status_t Jia_SpeedLoop_Init(jia_speed_loop_t *loop,
                                       jia_motor_channel_t channel,
                                       float kp, float ki, float kd);

jia_motor_status_t Jia_SpeedLoop_SetTargetRPM(jia_speed_loop_t *loop,
                                               float target_rpm);

float Jia_SpeedLoop_GetTargetRPM(const jia_speed_loop_t *loop);

jia_motor_status_t Jia_SpeedLoop_Update(jia_speed_loop_t *loop,
                                         float measured_rpm,
                                         float dt_seconds,
                                         int16_t *applied_duty_permille);

jia_motor_status_t Jia_SpeedLoop_UpdateWithEncoder(jia_speed_loop_t *loop,
                                                    jia_encoder_t *encoder,
                                                    uint32_t now_ms,
                                                    int16_t *applied_duty_permille);

jia_motor_status_t Jia_SpeedLoop_Stop(jia_speed_loop_t *loop,
                                       int16_t *applied_duty_permille);

#ifdef __cplusplus
}
#endif

#endif
