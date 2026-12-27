/**
 * @file jia_motor.c
 * @brief 甲｜TB6612 A 通道电机驱动模块（PA8 / PB12 / PB13 / PB14）。
 */
#include "jia_motor.h"

#define JIA_MOTOR_GPIO_PORT      GPIOB
#define JIA_MOTOR_AIN1_PIN       GPIO_PIN_12
#define JIA_MOTOR_AIN2_PIN       GPIO_PIN_13
#define JIA_MOTOR_STBY_PIN       GPIO_PIN_14

/* 只保存 CubeMX 已初始化的 TIM1 句柄，不在这里重复配置时钟、PWM 或 GPIO。 */
static TIM_HandleTypeDef *s_timer = NULL;
static uint8_t s_duty_percent = 0u;
static uint8_t s_enabled = 0u;

static uint16_t Jia_Motor_PercentToCompare(uint8_t percent)
{
    /* 1000 个计数对应 100%，所以 1% = 10 个计数；限幅后最大为 600。 */
    return (uint16_t)((uint32_t)percent *
                      (JIA_MOTOR_COMPARE_MAX / 100u));
}

static void Jia_Motor_ReleaseDirectionPins(void)
{
    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT,
                      JIA_MOTOR_AIN1_PIN | JIA_MOTOR_AIN2_PIN,
                      GPIO_PIN_RESET);
}

jia_motor_status_t Jia_Motor_Init(TIM_HandleTypeDef *htim)
{
    if ((htim == NULL) || (htim->Instance != TIM1))
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    /* 重入也按安全顺序处理：先待机、清比较值，再启动 PWM。 */
    s_timer = NULL;
    s_duty_percent = 0u;
    s_enabled = 0u;
    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_STBY_PIN, GPIO_PIN_RESET);
    Jia_Motor_ReleaseDirectionPins();
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, 0u);

    if (HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1) != HAL_OK)
    {
        return JIA_MOTOR_ERR_TIMER;
    }

    /*
     * TIM1 是高级定时器：仅 Start PWM 还不够，必须打开主输出 MOE。
     * 历史实测若不打开 MOE，PA8 会保持无效电平。
     */
    __HAL_TIM_MOE_ENABLE(htim);
    s_timer = htim;
    return JIA_MOTOR_OK;
}

jia_motor_status_t Jia_Motor_SetDirection(jia_motor_dir_t direction)
{
    if (s_timer == NULL)
    {
        return JIA_MOTOR_ERR_NOT_READY;
    }

    if (direction == JIA_MOTOR_DIR_FORWARD)
    {
        /* 当前 A 通道实物验证的方向：AIN1=1，AIN2=0。 */
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_AIN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_AIN2_PIN, GPIO_PIN_RESET);
    }
    else if (direction == JIA_MOTOR_DIR_REVERSE)
    {
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_AIN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_AIN2_PIN, GPIO_PIN_SET);
    }
    else
    {
        return JIA_MOTOR_ERR_ARGUMENT;
    }

    return JIA_MOTOR_OK;
}

void Jia_Motor_SetDutyPercent(uint8_t percent)
{
    if (s_timer == NULL)
    {
        return;
    }

    if (percent > JIA_MOTOR_MAX_DUTY_PERCENT)
    {
        percent = JIA_MOTOR_MAX_DUTY_PERCENT;
    }

    s_duty_percent = percent;
    __HAL_TIM_SET_COMPARE(s_timer, TIM_CHANNEL_1,
                          Jia_Motor_PercentToCompare(percent));
}

uint8_t Jia_Motor_GetDutyPercent(void)
{
    return s_duty_percent;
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

    /* 先断电使能，再撤销 PWM 和方向命令，避免停机过程中再给力矩。 */
    HAL_GPIO_WritePin(JIA_MOTOR_GPIO_PORT, JIA_MOTOR_STBY_PIN, GPIO_PIN_RESET);
    s_enabled = 0u;
    s_duty_percent = 0u;
    __HAL_TIM_SET_COMPARE(s_timer, TIM_CHANNEL_1, 0u);
    Jia_Motor_ReleaseDirectionPins();
}

uint8_t Jia_Motor_IsInitialized(void)
{
    return (s_timer != NULL) ? 1u : 0u;
}

uint8_t Jia_Motor_IsEnabled(void)
{
    return s_enabled;
}
