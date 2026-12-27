/**
 * @file stm32f1xx_hal.h
 * @brief Host-only HAL mock for Core/Tests/test_jia_motor.c. NOT ST firmware HAL!
 *
 * 仅模拟 jia_motor.c 用到的最小接口，用普通 C 编译器即可跑逻辑单元测试。
 * 真正上板仍由团队 CubeMX 工程的 ST HAL 编译；不要把本目录加入固件 include。
 */
#ifndef JIA_TEST_MOCK_STM32F1XX_HAL_H
#define JIA_TEST_MOCK_STM32F1XX_HAL_H

#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;

typedef struct { int id; } TIM_TypeDef;
typedef struct { int id; } GPIO_TypeDef;

extern TIM_TypeDef mock_tim1, mock_tim2, mock_tim3, mock_tim4;
extern GPIO_TypeDef mock_gpioa, mock_gpiob;

#define TIM1 (&mock_tim1)
#define TIM2 (&mock_tim2)
#define TIM3 (&mock_tim3)
#define TIM4 (&mock_tim4)
#define GPIOA (&mock_gpioa)
#define GPIOB (&mock_gpiob)

typedef struct
{
    TIM_TypeDef *Instance;
    uint16_t counter;
    uint16_t compare[5];
    uint8_t pwm_started[5];
    uint8_t encoder_started;
} TIM_HandleTypeDef;

#define GPIO_PIN_10 ((uint16_t)0x0400u)
#define GPIO_PIN_11 ((uint16_t)0x0800u)
#define GPIO_PIN_12 ((uint16_t)0x1000u)
#define GPIO_PIN_13 ((uint16_t)0x2000u)
#define GPIO_PIN_14 ((uint16_t)0x4000u)

typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 } GPIO_PinState;

#define TIM_CHANNEL_1  1u
#define TIM_CHANNEL_2  2u
#define TIM_CHANNEL_3  3u
#define TIM_CHANNEL_4  4u
#define TIM_CHANNEL_ALL 0x3Cu

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState state);

void mock_hal_set_compare(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value);
uint32_t mock_hal_get_counter(TIM_HandleTypeDef *htim);
void mock_hal_moe_enable(TIM_HandleTypeDef *htim);

#define __HAL_TIM_SET_COMPARE(htim, channel, value) \
    mock_hal_set_compare((htim), (channel), (uint32_t)(value))
#define __HAL_TIM_GET_COUNTER(htim) ((uint32_t)mock_hal_get_counter((htim)))
#define __HAL_TIM_MOE_ENABLE(htim) mock_hal_moe_enable((htim))

/* ---- Test-only inspection/control helpers implemented in mock_hal.c ---- */
void mock_hal_reset(void);
uint16_t mock_hal_compare(const TIM_HandleTypeDef *htim, uint32_t channel);
uint16_t mock_hal_gpio(GPIO_TypeDef *port);
uint8_t mock_hal_pwm_was_started(const TIM_HandleTypeDef *htim, uint32_t channel);
uint8_t mock_hal_moe_was_enabled(const TIM_HandleTypeDef *htim);
void mock_hal_fail_next_pwm_channel(uint32_t channel);
void mock_hal_fail_encoder_start(uint8_t yes);

#endif /* JIA_TEST_MOCK_STM32F1XX_HAL_H */
