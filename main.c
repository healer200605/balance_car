#include "main.h"
#include "OLED.h"
#include "MPU6050.h"
#include "PID.h"
#include <math.h>

TIM_HandleTypeDef htim1;

int16_t AX, AY, AZ, GX, GY, GZ;
volatile uint8_t TimerErrorFlag;
volatile uint16_t TimerCount;

float AngleAcc;//存储加速度计计算得到的俯仰角
float AngleGyro;//存储角速度积分得到的角度
float Angle;//滤波后得到的稳定角度

PID_t AnglePID = {
	.Kp = 5,
	.Ki = 0.1,
	.Kd = 3,

	.OutMax = 100,
	.OutMin = -100,
};

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);

int main(void)
{
	HAL_Init();
	SystemClock_Config();
	MX_GPIO_Init();

	OLED_Init();
	MPU6050_Init();
	PID_Init(&AnglePID);

	MX_TIM1_Init();

	while (1)
	{
		OLED_Printf(0, 0, OLED_8X16, "%+06d", AX);
		OLED_Printf(0, 16, OLED_8X16, "%+06d", AY);
		OLED_Printf(0, 32, OLED_8X16, "%+06d", AZ);
		OLED_Printf(64, 0, OLED_8X16, "%+06d", GX);
		OLED_Printf(64, 16, OLED_8X16, "%+06d", GY);
		OLED_Printf(64, 32, OLED_8X16, "%+06d", GZ);
		OLED_Printf(0, 48, OLED_8X16, "Flag:%1d", TimerErrorFlag);
		OLED_Printf(64, 48, OLED_8X16, "C:%05d", TimerCount);
		OLED_Update();
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	static uint16_t Count0;

	if (htim->Instance != TIM1)
	{
		return;
	}

	Count0++;
	if (Count0 >= 10)
	{
		Count0 = 0;
		MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);

		AngleAcc = -atan2(AX, AZ) / 3.14159 * 180;

		AngleGyro = Angle + GY / 32768.0 * 2000 * 0.01;

		float Alpha = 0.01f;
		Angle = Alpha * AngleAcc + (1 - Alpha) * AngleGyro;

		/*
		 * 角度环计算保留在 10ms 中断中。当前工程未接入电机、按键、编码器和
		 * 串口模块，后续接入时直接使用 AnglePID.Out 作为电机控制量。
		 */
		AnglePID.Actual = Angle;
		PID_Update(&AnglePID);
	}

	/* 若本次中断处理期间又产生了一次更新事件，说明中断处理超时 */
	if (__HAL_TIM_GET_FLAG(htim, TIM_FLAG_UPDATE) != RESET)
	{
		TimerErrorFlag = 1;
		__HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);
	}

	TimerCount = __HAL_TIM_GET_COUNTER(htim);
}

/**
  * @brief 系统时钟配置：HSE 8MHz -> PLL x9 -> SYSCLK 72MHz
  * @retval None
  */
void SystemClock_Config(void)
{
	RCC_OscInitTypeDef RCC_OscInitStruct = {0};
	RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
	RCC_OscInitStruct.HSEState = RCC_HSE_ON;
	RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
	RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		Error_Handler();
	}

	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
	                            | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
  * @brief TIM1 时基配置：72MHz / 72 / 1000 = 1kHz（1ms 更新中断）
  * @retval None
  */
static void MX_TIM1_Init(void)
{
	__HAL_RCC_TIM1_CLK_ENABLE();

	htim1.Instance = TIM1;
	htim1.Init.Prescaler = 72 - 1;
	htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim1.Init.Period = 1000 - 1;
	htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim1.Init.RepetitionCounter = 0;
	htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
	{
		Error_Handler();
	}

	HAL_NVIC_SetPriority(TIM1_UP_IRQn, 2, 0);
	HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);

	if (HAL_TIM_Base_Start_IT(&htim1) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
  * @brief 使能本工程用到的 GPIO 端口时钟
  * @retval None
  */
static void MX_GPIO_Init(void)
{
	__HAL_RCC_GPIOB_CLK_ENABLE();
}

/**
  * @brief 初始化错误处理
  * @retval None
  */
void Error_Handler(void)
{
	__disable_irq();
	while (1)
	{
	}
}
