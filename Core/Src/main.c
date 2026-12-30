#include "main.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "MyI2C.h"
#include "OLED.h"
#include "MPU6050.h"
#include "PID.h"
#include "jia_motor.h"

#define ADC_V_COEF              330u
#define CONTROL_PERIOD_MS       10u
#define OLED_PERIOD_MS          200u
#define UART_PERIOD_MS          50u
#define MAX_MOTOR_DUTY_PERMILLE 150
#define MOTOR_TEST_DUTY_PERMILLE 250
#define MOTOR_TEST_DURATION_MS   2000u
#define MOTOR_RAMP_STEP_PERMILLE 25

#define JIA_MOTOR_B_INVERT       0

#define MOTOR_SHARE_CHANNEL_A    0

#define AUTO_MOTOR_TEST          1
#define AUTO_STEP_MS             2200u
#define AUTO_GAP_MS              800u

ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart1;
TIM_HandleTypeDef htim1;

static PID_t AnglePID;
static float AngleAcc, AngleGyro, Angle;

static uint16_t calib_cnt = 0u;
static float calib_acc_sum = 0.0f;
static float calib_gyro_sum = 0.0f;
static float AngleZero = 0.0f;
static float GyroBias = 0.0f;
static uint8_t motor_enabled = 0u;
static uint8_t motor_test_active = 0u;
static uint8_t motor_test_mode = 0u;
static uint32_t motor_test_until_ms = 0u;
static uint8_t auto_test_enabled = 0u;
static uint8_t auto_drive_on = 0u;
static uint8_t auto_pattern_idx = 0u;
static uint32_t auto_next_ms = 0u;
static const uint8_t auto_pat_table[3] = {1u, 2u, 3u};
static uint32_t last_control_ms = 0u;
static uint32_t last_oled_ms = 0u;
static uint32_t last_uart_ms = 0u;

static int16_t duty_cmd_a = 0, duty_cmd_b = 0;
static int16_t duty_tgt_a = 0, duty_tgt_b = 0;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_PWM_Init(void);

static float wrap180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void Motor_WriteBoth(int16_t da, int16_t db)
{
#if MOTOR_SHARE_CHANNEL_A
  int16_t d = (da != 0) ? da : db;
  (void)Jia_Motor_SetSignedDuty(JIA_MOTOR_A, d);
#else
  (void)Jia_Motor_SetSignedDuty(JIA_MOTOR_A, da);
  (void)Jia_Motor_SetSignedDuty(JIA_MOTOR_B, db);
#endif
}

static int16_t Motor_RampStep(int16_t cur, int16_t tgt)
{
  if (cur < tgt)
  {
    cur = (int16_t)(cur + MOTOR_RAMP_STEP_PERMILLE);
    if (cur > tgt) cur = tgt;
  }
  else if (cur > tgt)
  {
    cur = (int16_t)(cur - MOTOR_RAMP_STEP_PERMILLE);
    if (cur < tgt) cur = tgt;
  }
  return cur;
}

static void Motor_TickRamp(void)
{
  duty_cmd_a = Motor_RampStep(duty_cmd_a, duty_tgt_a);
  duty_cmd_b = Motor_RampStep(duty_cmd_b, duty_tgt_b);
  Motor_WriteBoth(duty_cmd_a, duty_cmd_b);
}

static void Motor_StopNow(void)
{
  duty_cmd_a = 0;
  duty_cmd_b = 0;
  duty_tgt_a = 0;
  duty_tgt_b = 0;
  Motor_WriteBoth(0, 0);
}

static void Motor_StartTest(uint8_t mode, uint32_t now)
{
  int16_t d = MOTOR_TEST_DUTY_PERMILLE;
  int16_t db = JIA_MOTOR_B_INVERT ? (int16_t)(-d) : d;

  Motor_StopNow();
  Jia_Motor_Enable();
  motor_enabled = 1u;
  motor_test_active = 1u;
  motor_test_mode = mode;
  motor_test_until_ms = now + MOTOR_TEST_DURATION_MS;
  duty_tgt_a = (mode == 1u || mode == 3u) ? d : (int16_t)0;
  duty_tgt_b = (mode == 2u || mode == 3u) ? db : (int16_t)0;
  Motor_TickRamp();
}

static void Auto_ApplyPattern(uint8_t pat)
{
  int16_t d = MOTOR_TEST_DUTY_PERMILLE;
  int16_t db = JIA_MOTOR_B_INVERT ? (int16_t)(-d) : d;

  if (pat == 0u)
  {
    Motor_StopNow();
    return;
  }
  duty_tgt_a = (pat & 1u) ? d : (int16_t)0;
  duty_tgt_b = (pat & 2u) ? db : (int16_t)0;
}

int main(void)
{

  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_PWM_Init();

  MyI2C_Init();
  OLED_Init();
  APP_MPU6050_Init();

  PID_Init(&AnglePID);
  AnglePID.Kp = 5.0f;
  AnglePID.Ki = 0.1f;
  AnglePID.Kd = 3.0f;
  AnglePID.OutMax = 100.0f;
  AnglePID.OutMin = -100.0f;

  (void)Jia_Motor_Init(&htim1);
  motor_enabled = 0u;

  {
    uint8_t hello[] = "balance_car ready (E=enable, D=stop, A/B/T=motor test)\r\n";
    HAL_UART_Transmit(&huart1, hello, sizeof(hello) - 1u, HAL_MAX_DELAY);
  }

  while (1)
  {

    uint32_t now = HAL_GetTick();
    uint8_t rx = 0u;

    if (HAL_UART_Receive(&huart1, &rx, 1u, 0u) == HAL_OK)
    {

      if (rx == 'E' || rx == 'e' || rx == 'D' || rx == 'd' ||
          rx == 'A' || rx == 'a' || rx == 'B' || rx == 'b' ||
          rx == 'T' || rx == 't')
      {
        auto_test_enabled = 0u;
        auto_drive_on = 0u;
        Motor_StopNow();
      }

      if (rx == 'E' || rx == 'e')
      {
        Jia_Motor_Enable();
        motor_enabled = 1u;
      }
      else if (rx == 'D' || rx == 'd')
      {
        Jia_Motor_Disable();
        motor_enabled = 0u;
        motor_test_active = 0u;
        motor_test_mode = 0u;
        Motor_StopNow();
      }
      else if (rx == 'A' || rx == 'a')
      {
        Motor_StartTest(1u, now);
        {
          uint8_t msg[] = "motor test: A only 2s\r\n";
          HAL_UART_Transmit(&huart1, msg, sizeof(msg) - 1u, HAL_MAX_DELAY);
        }
      }
      else if (rx == 'B' || rx == 'b')
      {
        Motor_StartTest(2u, now);
        {
          uint8_t msg[] = "motor test: B only 2s\r\n";
          HAL_UART_Transmit(&huart1, msg, sizeof(msg) - 1u, HAL_MAX_DELAY);
        }
      }
      else if (rx == 'T' || rx == 't')
      {
        Motor_StartTest(3u, now);
        {
          uint8_t msg[] = "motor test: A+B 2s\r\n";
          HAL_UART_Transmit(&huart1, msg, sizeof(msg) - 1u, HAL_MAX_DELAY);
        }
      }
    }

    if ((int32_t)(now - last_control_ms) >= (int32_t)CONTROL_PERIOD_MS)
    {
      int16_t ax, ay, az, gx, gy, gz;

      if (motor_test_active && (int32_t)(now - motor_test_until_ms) >= 0)
      {
        motor_test_active = 0u;
        motor_test_mode = 0u;
        Motor_StopNow();
      }

      MPU6050_GetRaw(&ax, &ay, &az, &gx, &gy, &gz);

      if (calib_cnt < 50u)
      {
        calib_acc_sum += -atan2((float)ax, (float)az) / 3.14159f * 180.0f;
        calib_gyro_sum += (float)gy / 32768.0f * 2000.0f;
        calib_cnt++;
        if (calib_cnt == 50u)
        {
          AngleZero = calib_acc_sum / 50.0f;
          GyroBias = calib_gyro_sum / 50.0f;
          Angle = 0.0f;
#if AUTO_MOTOR_TEST

          Jia_Motor_Enable();
          motor_enabled = 1u;
          auto_test_enabled = 1u;
          auto_drive_on = 1u;
          auto_pattern_idx = 0u;
          auto_next_ms = now + AUTO_STEP_MS;
          Auto_ApplyPattern(auto_pat_table[0]);
          Motor_TickRamp();
#endif
        }
        last_control_ms = now;
      }
      else
      {
        float gyro_dps;

        AngleAcc = wrap180(-atan2((float)ax, (float)az) / 3.14159f * 180.0f - AngleZero);
        gyro_dps = (float)gy / 32768.0f * 2000.0f - GyroBias;
        AngleGyro = Angle + gyro_dps * (CONTROL_PERIOD_MS / 1000.0f);
        Angle = 0.9f * AngleGyro + 0.1f * AngleAcc;
        if (Angle > 90.0f)  Angle = 90.0f;
        if (Angle < -90.0f) Angle = -90.0f;

        AnglePID.Target = 0.0f;
        AnglePID.Actual = Angle;
        PID_Update(&AnglePID);

#if AUTO_MOTOR_TEST
        if (auto_test_enabled)
        {
          if ((int32_t)(now - auto_next_ms) >= 0)
          {
            if (auto_drive_on)
            {
              auto_drive_on = 0u;
              auto_next_ms = now + AUTO_GAP_MS;
              Auto_ApplyPattern(0u);
            }
            else
            {
              auto_pattern_idx = (auto_pattern_idx + 1u) % 3u;
              auto_drive_on = 1u;
              auto_next_ms = now + AUTO_STEP_MS;
              Auto_ApplyPattern(auto_pat_table[auto_pattern_idx]);
            }
          }
          if (auto_drive_on)
          {
            Motor_TickRamp();
          }
        }
#endif

        if (motor_enabled && !motor_test_active && !auto_test_enabled)
        {
          int16_t duty = (int16_t)(AnglePID.Out * 1.5f);
          int16_t duty_b;
          if (duty > MAX_MOTOR_DUTY_PERMILLE) duty = MAX_MOTOR_DUTY_PERMILLE;
          if (duty < -MAX_MOTOR_DUTY_PERMILLE) duty = -MAX_MOTOR_DUTY_PERMILLE;

          duty_b = JIA_MOTOR_B_INVERT ? (int16_t)(-duty) : duty;
          duty_tgt_a = duty;
          duty_tgt_b = duty_b;
          Motor_TickRamp();
        }
        last_control_ms = now;
      }
    }

    if ((int32_t)(now - last_oled_ms) >= (int32_t)OLED_PERIOD_MS)
    {
      int16_t a10 = (int16_t)(Angle * 10.0f);
      OLED_Clear();
      OLED_Printf(0, 0, OLED_8X16, "Angle:%+06d", a10);
      OLED_Printf(0, 16, OLED_8X16, "EN:%d", motor_enabled);
      OLED_Update();
      last_oled_ms = now;
    }

    if ((int32_t)(now - last_uart_ms) >= (int32_t)UART_PERIOD_MS)
    {
      uint16_t adc_val;
      uint16_t v;
      char buf[96];
      int16_t a10 = (int16_t)(Angle * 10.0f);

      HAL_ADC_Start(&hadc1);
      HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
      adc_val = HAL_ADC_GetValue(&hadc1);
      v = (uint16_t)((uint32_t)adc_val * ADC_V_COEF / 4095u);

      sprintf(buf, "adc:%d V:%d.%02d A:%d.%d EN:%d DA:%d DB:%d\r\n",
              adc_val, v / 100, v % 100, a10 / 10,
              (a10 < 0) ? (-a10 % 10) : (a10 % 10), motor_enabled,
              Jia_Motor_GetSignedDuty(JIA_MOTOR_A),
              Jia_Motor_GetSignedDuty(JIA_MOTOR_B));
      HAL_UART_Transmit(&huart1, (uint8_t *)buf, strlen(buf), HAL_MAX_DELAY);
      last_uart_ms = now;
    }
  }

}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_1CYCLE_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_TIM1_PWM_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                        GPIO_PIN_13 | GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                           GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }

  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  GPIO_InitStruct.Pin  = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
