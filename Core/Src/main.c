/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Integrated balance-car firmware (healer + jia + yi)
  *                   healer: PA0 ADC battery divider, PA9/PA10 UART report
  *                   jia:    TIM1 PWM (PA8/PA11), PB10..PB14 TB6612, encoder API
  *                   yi:     PB8/PB9 shared software I2C -> OLED + MPU6050 + PID
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "MyI2C.h"
#include "OLED.h"
#include "MPU6050.h"
#include "PID.h"
#include "jia_motor.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* R2 = 47K, R1 = 10K -> midpoint = Vbat * 10/57; coefficient 330 shows PA0 voltage.
   Change to 1881 to display the raw 12V battery voltage (midpoint * 5.7). */
#define ADC_V_COEF              330u
#define CONTROL_PERIOD_MS       10u
#define OLED_PERIOD_MS          200u  /* 5 Hz is plenty for Angle/EN, saves CPU heat */
#define UART_PERIOD_MS          50u
#define MAX_MOTOR_DUTY_PERMILLE 150   /* conservative +/-15% for balance loop */
#define MOTOR_TEST_DUTY_PERMILLE 250  /* 25%: enough to overcome static friction on both wheels */
#define MOTOR_TEST_DURATION_MS   2000u
#define MOTOR_RAMP_STEP_PERMILLE 25   /* +25 per 10 ms -> 100 ms soft start, limits stall current */
/* Two-wheel self-balancing car: both wheels drive in the SAME direction.
   Set to 1 only if the B motor is physically mounted mirrored to A. */
#define JIA_MOTOR_B_INVERT       0
/* Independent A/B drive on the integrated TB6612 board:
   A = PA8/PB12/PB13, B = PA11/PB10/PB11, STBY = PB14 (shared).
   Set to 1 only as a fallback if B-channel wiring is not connected. */
#define MOTOR_SHARE_CHANNEL_A    0
/* Power-on automatic A / B / A+B bench cycle (no UART needed).
   Set to 0 to disable and use UART commands E/D/A/B/T instead. */
#define AUTO_MOTOR_TEST          1
#define AUTO_STEP_MS             2200u  /* 100 ms ramp + 2.1 s run */
#define AUTO_GAP_MS              800u   /* longer off time so motors/driver cool down */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart1;
TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
static PID_t AnglePID;
static float AngleAcc, AngleGyro, Angle;
/* Power-on calibration: assume the board is held still for the first 0.5 s,
   learn the mounting zero offset and gyro bias so Angle starts at 0.0 deg. */
static uint16_t calib_cnt = 0u;
static float calib_acc_sum = 0.0f;
static float calib_gyro_sum = 0.0f;
static float AngleZero = 0.0f;
static float GyroBias = 0.0f;
static uint8_t motor_enabled = 0u;
static uint8_t motor_test_active = 0u;
static uint8_t motor_test_mode = 0u;   /* 1=A only, 2=B only, 3=A+B */
static uint32_t motor_test_until_ms = 0u;
static uint8_t auto_test_enabled = 0u;
static uint8_t auto_drive_on = 0u;
static uint8_t auto_pattern_idx = 0u;  /* 0=A, 1=B, 2=A+B */
static uint32_t auto_next_ms = 0u;
static const uint8_t auto_pat_table[3] = {1u, 2u, 3u}; /* bit0=A, bit1=B */
static uint32_t last_control_ms = 0u;
static uint32_t last_oled_ms = 0u;
static uint32_t last_uart_ms = 0u;
/* Soft-start ramp state: duty_cmd follows duty_tgt in 10 ms steps */
static int16_t duty_cmd_a = 0, duty_cmd_b = 0;
static int16_t duty_tgt_a = 0, duty_tgt_b = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_PWM_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static float wrap180(float a)
{
    while (a >  180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

/* Write both channels; in shared-A mode both boards listen to PA8/PB12/PB13,
   so merge commands into A to avoid B overwriting A's CCR with 0. */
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

/* Called once every 10 ms control tick: ramps toward target to avoid a sudden
   stall-current spike (which makes motors stutter and heats the board). */
static void Motor_TickRamp(void)
{
  duty_cmd_a = Motor_RampStep(duty_cmd_a, duty_tgt_a);
  duty_cmd_b = Motor_RampStep(duty_cmd_b, duty_tgt_b);
  Motor_WriteBoth(duty_cmd_a, duty_cmd_b);
}

/* Immediate stop (no ramp) for pause gaps and emergency stop */
static void Motor_StopNow(void)
{
  duty_cmd_a = 0;
  duty_cmd_b = 0;
  duty_tgt_a = 0;
  duty_tgt_b = 0;
  Motor_WriteBoth(0, 0);
}

/* mode: 1 = A only, 2 = B only, 3 = A+B. Wheels must be lifted. */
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

/* auto pattern: bit0 -> A, bit1 -> B; 0 stops both (immediate) */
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
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_PWM_Init();
  /* USER CODE BEGIN 2 */
  MyI2C_Init();                 /* PB8=SCL, PB9=SDA, shared bus */
  OLED_Init();
  APP_MPU6050_Init();

  PID_Init(&AnglePID);
  AnglePID.Kp = 5.0f;
  AnglePID.Ki = 0.1f;
  AnglePID.Kd = 3.0f;
  AnglePID.OutMax = 100.0f;
  AnglePID.OutMin = -100.0f;

  (void)Jia_Motor_Init(&htim1); /* safe idle: STBY low, both duties 0 */
  motor_enabled = 0u;           /* send 'E' over UART to enable, 'D' to stop */

  {
    uint8_t hello[] = "balance_car ready (E=enable, D=stop, A/B/T=motor test)\r\n";
    HAL_UART_Transmit(&huart1, hello, sizeof(hello) - 1u, HAL_MAX_DELAY);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    uint8_t rx = 0u;

    /* Non-blocking UART command: 'E' enables STBY, 'D' emergency-stops */
    if (HAL_UART_Receive(&huart1, &rx, 1u, 0u) == HAL_OK)
    {
      /* Any valid command cancels the power-on auto cycle before taking over */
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

    /* 10 ms balance control tick (non-blocking, no HAL_Delay in loop) */
    if ((int32_t)(now - last_control_ms) >= (int32_t)CONTROL_PERIOD_MS)
    {
      int16_t ax, ay, az, gx, gy, gz;

      /* When 'T' test expires, stop both channels and hand back to the balance loop */
      if (motor_test_active && (int32_t)(now - motor_test_until_ms) >= 0)
      {
        motor_test_active = 0u;
        motor_test_mode = 0u;
        Motor_StopNow();
      }

      MPU6050_GetRaw(&ax, &ay, &az, &gx, &gy, &gz);

      /* First 50 ticks (0.5 s): learn mounting zero and gyro bias while still */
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
          /* After 0.5 s still calibration, auto-run A -> B -> A+B bench cycle */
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
        /* Complementary filter: accel angle removes the mounting offset,
           bias-corrected gyro gives the fast response, accel pulls drift back */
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
              Auto_ApplyPattern(0u);   /* 0.5 s pause, both off */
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
            Motor_TickRamp();   /* 10 ms soft-start ramp during each drive segment */
          }
        }
#endif

        if (motor_enabled && !motor_test_active && !auto_test_enabled)
        {
          int16_t duty = (int16_t)(AnglePID.Out * 1.5f);
          int16_t duty_b;
          if (duty > MAX_MOTOR_DUTY_PERMILLE) duty = MAX_MOTOR_DUTY_PERMILLE;
          if (duty < -MAX_MOTOR_DUTY_PERMILLE) duty = -MAX_MOTOR_DUTY_PERMILLE;
          /* Coaxial two-wheel balancer: both wheels drive the SAME direction
             to chase upright. Flip B only if its motor is mounted mirrored. */
          duty_b = JIA_MOTOR_B_INVERT ? (int16_t)(-duty) : duty;
          duty_tgt_a = duty;
          duty_tgt_b = duty_b;
          Motor_TickRamp();
        }
        last_control_ms = now;
      }
    }

    /* 100 ms OLED refresh (slowed down so it never blocks the control loop) */
    if ((int32_t)(now - last_oled_ms) >= (int32_t)OLED_PERIOD_MS)
    {
      int16_t a10 = (int16_t)(Angle * 10.0f);
      OLED_Clear();
      OLED_Printf(0, 0, OLED_8X16, "Angle:%+06d", a10);
      OLED_Printf(0, 16, OLED_8X16, "EN:%d", motor_enabled);
      OLED_Update();
      last_oled_ms = now;
    }

    /* 50 ms battery voltage report over USART1 */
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
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration (HSI 8 MHz, no PLL)
  * @retval None
  */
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

/**
  * @brief ADC1 Initialization Function (PA0 = ADC1_IN0)
  * @retval None
  */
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

/**
  * @brief USART1 Initialization Function (PA9 TX, PA10 RX, 115200)
  * @retval None
  */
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

/**
  * @brief TIM1 PWM Initialization for jia_motor (HSI 8MHz, 8 kHz)
  *        PA8 = CH1 (PWMA), PA11 = CH4 (PWMB)
  *        8 kHz instead of 111 Hz gives smooth torque at low duty, so the
  *        weaker/higher-friction wheel no longer stutters or stalls.
  * @retval None
  */
static void MX_TIM1_PWM_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* TB6612 direction pins: PB10/BIN1, PB11/BIN2, PB12/AIN1, PB13/AIN2, PB14/STBY */
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                        GPIO_PIN_13 | GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 |
                           GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_RESET);

  /* PWM pins: PA8 / PA11 alternate-function push-pull */
  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;     /* 8 MHz / (0+1) / 1000 = 8 kHz, ARR stays 0..999 */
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

/**
  * @brief GPIO Initialization Function
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Keep unused PB15 as analog high-Z: floating digital input draws extra
     current and can overheat the MCU when a wire brushes against it. */
  GPIO_InitStruct.Pin  = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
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
#endif /* USE_FULL_ASSERT */
