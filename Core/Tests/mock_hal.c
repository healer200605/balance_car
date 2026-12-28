/** @file mock_hal.c @brief Minimal HAL mock implementation for host unit tests. */
#include "stm32f1xx_hal.h"
#include <string.h>

TIM_TypeDef mock_tim1 = {1};
TIM_TypeDef mock_tim2 = {2};
TIM_TypeDef mock_tim3 = {3};
TIM_TypeDef mock_tim4 = {4};
GPIO_TypeDef mock_gpioa = {101};
GPIO_TypeDef mock_gpiob = {102};

static uint16_t s_gpioa;
static uint16_t s_gpiob;
static uint8_t s_moe_enabled;
static uint32_t s_fail_pwm_channel;
static uint8_t s_fail_encoder;

void mock_hal_reset(void)
{
    s_gpioa = 0u;
    s_gpiob = 0u;
    s_moe_enabled = 0u;
    s_fail_pwm_channel = 0u;
    s_fail_encoder = 0u;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (!htim || channel > 4u)
    {
        return HAL_ERROR;
    }
    if (s_fail_pwm_channel == channel)
    {
        return HAL_ERROR;
    }
    htim->pwm_started[channel] = 1u;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (!htim || channel > 4u)
    {
        return HAL_ERROR;
    }
    htim->pwm_started[channel] = 0u;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)channel;
    if (!htim || s_fail_encoder)
    {
        return HAL_ERROR;
    }
    htim->encoder_started = 1u;
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state)
{
    uint16_t *target = NULL;
    if (port == GPIOA)
    {
        target = &s_gpioa;
    }
    else if (port == GPIOB)
    {
        target = &s_gpiob;
    }
    if (target != NULL)
    {
        if (state == GPIO_PIN_SET)
        {
            *target |= pins;
        }
        else
        {
            *target &= (uint16_t)(~pins);
        }
    }
}

void mock_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value)
{
    if (htim && channel <= 4u)
    {
        htim->compare[channel] = (uint16_t)value;
    }
}

uint32_t mock_hal_get_counter(TIM_HandleTypeDef *htim)
{
    return htim ? (uint32_t)htim->counter : 0u;
}

void mock_hal_moe_enable(TIM_HandleTypeDef *htim)
{
    if (htim && htim->Instance == TIM1)
    {
        s_moe_enabled = 1u;
    }
}

uint16_t mock_hal_compare(const TIM_HandleTypeDef *htim, uint32_t channel)
{
    return (htim && channel <= 4u) ? htim->compare[channel] : 0xFFFFu;
}

uint16_t mock_hal_gpio(GPIO_TypeDef *port)
{
    if (port == GPIOA) return s_gpioa;
    if (port == GPIOB) return s_gpiob;
    return 0xFFFFu;
}

uint8_t mock_hal_pwm_was_started(const TIM_HandleTypeDef *htim, uint32_t channel)
{
    return (htim && channel <= 4u) ? htim->pwm_started[channel] : 0u;
}

uint8_t mock_hal_moe_was_enabled(const TIM_HandleTypeDef *htim)
{
    (void)htim;
    return s_moe_enabled;
}

void mock_hal_fail_next_pwm_channel(uint32_t channel)
{
    s_fail_pwm_channel = channel;
}

void mock_hal_fail_encoder_start(uint8_t yes)
{
    s_fail_encoder = yes;
}
