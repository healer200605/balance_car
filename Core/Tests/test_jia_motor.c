/**
 * @file test_jia_motor.c
 * @brief Host-side unit tests for Core/Src/jia_motor.c using the mock HAL.
 *
 * Build & run from repository root (normal GCC/Clang):
 *   cc -std=c11 -Wall -Wextra -Werror -I Core/Tests/mocks -I Core/Src \
 *      Core/Src/jia_motor.c Core/Tests/mock_hal.c Core/Tests/test_jia_motor.c \
 *      -lm -o build_host_test/jia_motor_tests
 *
 * These tests verify software state, PWM compare values, GPIO direction bits,
 * wraparound arithmetic and control math. They do NOT prove real motor polarity,
 * encoder electrical compatibility, PID stability or that code was flashed.
 */
#include "jia_motor.h"
#include "stm32f1xx_hal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_checks = 0;
static int s_failures = 0;

#define CHECK(condition) do { \
    ++s_checks; \
    if (!(condition)) { \
        ++s_failures; \
        printf("FAIL line %d: %s\n", __LINE__, #condition); \
    } \
} while (0)

#define CHECK_NEAR(actual, expected, eps) \
    CHECK(fabsf((float)(actual) - (float)(expected)) <= (float)(eps))

static TIM_HandleTypeDef s_htim1;
static TIM_HandleTypeDef s_htim3;

static int gpio_b_has(uint16_t mask)
{
    return (mock_hal_gpio(GPIOB) & mask) == mask;
}

static int gpio_b_clear(uint16_t mask)
{
    return (mock_hal_gpio(GPIOB) & mask) == 0u;
}

static void prepare_tim1(void)
{
    mock_hal_reset();
    memset(&s_htim1, 0, sizeof(s_htim1));
    s_htim1.Instance = TIM1;
}

static void init_motor_enabled(void)
{
    prepare_tim1();
    CHECK(Jia_Motor_Init(&s_htim1) == JIA_MOTOR_OK);
    Jia_Motor_Enable();
}

static void test_motor_not_ready_and_bad_args(void)
{
    TIM_HandleTypeDef wrong = {0};
    prepare_tim1();

    CHECK(Jia_Motor_IsInitialized() == 0u);
    CHECK(Jia_Motor_IsEnabled() == 0u);
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_A, 100) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_Motor_SetChannelDirection(JIA_MOTOR_B, JIA_MOTOR_DIR_FORWARD) ==
          JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_Motor_SetChannelDutyPercent(JIA_MOTOR_B, 20) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 0);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_B) == 0u);

    CHECK(Jia_Motor_Init(NULL) == JIA_MOTOR_ERR_ARGUMENT);
    wrong.Instance = TIM3;
    CHECK(Jia_Motor_Init(&wrong) == JIA_MOTOR_ERR_ARGUMENT);
    Jia_Motor_Enable();
    Jia_Motor_Disable();
    CHECK(Jia_Motor_IsEnabled() == 0u);
}

static void test_motor_init_safe_state_and_failure(void)
{
    prepare_tim1();
    CHECK(Jia_Motor_Init(&s_htim1) == JIA_MOTOR_OK);
    CHECK(Jia_Motor_IsInitialized() == 1u);
    CHECK(Jia_Motor_IsEnabled() == 0u);
    CHECK(gpio_b_clear(GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(mock_hal_pwm_was_started(&s_htim1, TIM_CHANNEL_1) == 1u);
    CHECK(mock_hal_pwm_was_started(&s_htim1, TIM_CHANNEL_4) == 1u);
    CHECK(mock_hal_moe_was_enabled(&s_htim1) == 1u);
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_CHANNEL_COUNT, 100) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_Motor_SetChannelDirection(JIA_MOTOR_A, (jia_motor_dir_t)7) ==
          JIA_MOTOR_ERR_ARGUMENT);

    /* If CH4 cannot start, CH1 must be stopped again and module left unavailable. */
    prepare_tim1();
    mock_hal_fail_next_pwm_channel(TIM_CHANNEL_4);
    CHECK(Jia_Motor_Init(&s_htim1) == JIA_MOTOR_ERR_TIMER);
    CHECK(Jia_Motor_IsInitialized() == 0u);
    CHECK(mock_hal_pwm_was_started(&s_htim1, TIM_CHANNEL_1) == 0u);
    CHECK(mock_hal_pwm_was_started(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(mock_hal_moe_was_enabled(&s_htim1) == 0u);

    prepare_tim1();
    mock_hal_fail_next_pwm_channel(TIM_CHANNEL_1);
    CHECK(Jia_Motor_Init(&s_htim1) == JIA_MOTOR_ERR_TIMER);
    CHECK(Jia_Motor_IsInitialized() == 0u);
}

static void test_signed_duty_a_and_b_independent(void)
{
    init_motor_enabled();
    CHECK(Jia_Motor_IsEnabled() == 1u);
    CHECK(gpio_b_has(GPIO_PIN_14));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);

    /* A forward 30%: only A direction/compare change. */
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_A, 300) == JIA_MOTOR_OK);
    CHECK(gpio_b_has(GPIO_PIN_12));
    CHECK(gpio_b_clear(GPIO_PIN_13 | GPIO_PIN_10 | GPIO_PIN_11));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 300u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 300);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == 0);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_A) == 30u);

    /* Clamp beyond +60%. */
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_A, 32767) == JIA_MOTOR_OK);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 600u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 600);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_A) == 60u);

    /* Negative command reverses A only; B still uncommanded. */
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_A, -355) == JIA_MOTOR_OK);
    CHECK(gpio_b_clear(GPIO_PIN_12 | GPIO_PIN_10 | GPIO_PIN_11));
    CHECK(gpio_b_has(GPIO_PIN_13));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 355u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == -355);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_A) == 36u);

    /* B forward does not disturb A. */
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_B, 420) == JIA_MOTOR_OK);
    CHECK(gpio_b_has(GPIO_PIN_10 | GPIO_PIN_14));
    CHECK(gpio_b_clear(GPIO_PIN_11));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 420u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 355u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == 420);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == -355);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_B) == 42u);

    /* Clamp beyond −60%, then zero releases direction pins on B only. */
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_B, -32768) == JIA_MOTOR_OK);
    CHECK(gpio_b_clear(GPIO_PIN_10));
    CHECK(gpio_b_has(GPIO_PIN_11));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 600u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == -600);
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_B, 0) == JIA_MOTOR_OK);
    CHECK(gpio_b_clear(GPIO_PIN_10 | GPIO_PIN_11));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == 0);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == -355);

    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_A, 0) == JIA_MOTOR_OK);
    CHECK(gpio_b_clear(GPIO_PIN_12 | GPIO_PIN_13));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);
}

static void test_legacy_wrappers_and_global_disable(void)
{
    init_motor_enabled();

    /* Old A API: direction then duty, with 60% clamp. */
    CHECK(Jia_Motor_SetDirection(JIA_MOTOR_DIR_FORWARD) == JIA_MOTOR_OK);
    Jia_Motor_SetDutyPercent(25);
    CHECK(Jia_Motor_GetDutyPercent() == 25u);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_A) == 25u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 250);
    CHECK(gpio_b_has(GPIO_PIN_12) && gpio_b_clear(GPIO_PIN_13));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 250u);
    Jia_Motor_SetDutyPercent(100);
    CHECK(Jia_Motor_GetDutyPercent() == 60u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 600u);
    CHECK(Jia_Motor_SetDirection(JIA_MOTOR_DIR_REVERSE) == JIA_MOTOR_OK);
    CHECK(gpio_b_clear(GPIO_PIN_12) && gpio_b_has(GPIO_PIN_13));
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == -600);
    Jia_Motor_SetDutyPercent(0);
    CHECK(Jia_Motor_GetDutyPercent() == 0u);
    CHECK(gpio_b_clear(GPIO_PIN_12 | GPIO_PIN_13));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);

    /* New channel-specific separate APIs. */
    CHECK(Jia_Motor_SetChannelDirection(JIA_MOTOR_B, JIA_MOTOR_DIR_REVERSE) == JIA_MOTOR_OK);
    CHECK(gpio_b_clear(GPIO_PIN_10) && gpio_b_has(GPIO_PIN_11));
    CHECK(Jia_Motor_SetChannelDutyPercent(JIA_MOTOR_B, 200) == JIA_MOTOR_OK);
    CHECK(Jia_Motor_GetChannelDutyPercent(JIA_MOTOR_B) == 60u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == -600);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 600u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);

    /* Shared disable clears BOTH channels, does not auto-spin on re-enable. */
    CHECK(Jia_Motor_SetSignedDuty(JIA_MOTOR_A, 300) == JIA_MOTOR_OK);
    Jia_Motor_Disable();
    CHECK(Jia_Motor_IsEnabled() == 0u);
    CHECK(gpio_b_clear(GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 0);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == 0);
    Jia_Motor_Enable();
    CHECK(Jia_Motor_IsEnabled() == 1u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 0u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(gpio_b_clear(GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13));
}

static void prepare_encoder(TIM_HandleTypeDef *h, TIM_TypeDef *instance, uint16_t counter)
{
    memset(h, 0, sizeof(*h));
    h->Instance = instance;
    h->counter = counter;
}

static void test_encoder_measurement_wrap_and_direction(void)
{
    jia_encoder_t enc;
    TIM_HandleTypeDef wrong = {0};
    prepare_tim1();
    prepare_encoder(&s_htim3, TIM3, 0u);

    CHECK(Jia_Encoder_Init(NULL, &s_htim3, 1000.0f, 0u, 0u) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 0.0f, 0u, 0u) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, -5.0f, 0u, 0u) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1000.0f, 0u, 2u) == JIA_MOTOR_ERR_ARGUMENT);
    wrong.Instance = TIM1;
    CHECK(Jia_Encoder_Init(&enc, &wrong, 1000.0f, 0u, 0u) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_Encoder_Update(&enc, 100u) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_Encoder_GetRPM(&enc) == 0.0f);

    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1000.0f, 1000u, 0u) == JIA_MOTOR_OK);
    CHECK(s_htim3.encoder_started == 1u);
    CHECK(enc.initialized == 1u);
    CHECK(Jia_Encoder_GetRPM(&enc) == 0.0f);

    /* +105 counts in 100 ms with 1000 counts/rev = 63 RPM. */
    s_htim3.counter = 105u;
    CHECK(Jia_Encoder_Update(&enc, 1100u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 105);
    CHECK(Jia_Encoder_GetLastIntervalMs(&enc) == 100u);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), 63.0f, 1e-4f);

    /* Same timestamp: don't consume counts or divide by zero. */
    s_htim3.counter = 120u;
    CHECK(Jia_Encoder_Update(&enc, 1100u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 105);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), 63.0f, 1e-4f);
    CHECK(Jia_Encoder_Update(&enc, 1200u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 120);
    /* The counter advanced 105→120 across 100 ms since the last consumed sample. */
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), 9.0f, 1e-4f);

    /* Reverse short count → negative delta/RPM. */
    s_htim3.counter = 105u;
    CHECK(Jia_Encoder_Update(&enc, 1300u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 105);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), -9.0f, 1e-4f);

    /* Reset starts a fresh zero baseline at whatever hardware CNT now is. */
    CHECK(Jia_Encoder_Reset(&enc, 2000u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 0);
    CHECK(Jia_Encoder_GetRPM(&enc) == 0.0f);
    CHECK(Jia_Encoder_GetLastIntervalMs(&enc) == 0u);
    s_htim3.counter = 110u;
    CHECK(Jia_Encoder_Update(&enc, 2100u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 5);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), 3.0f, 1e-4f);

    CHECK(Jia_Encoder_SetCountsPerRev(&enc, 0.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_Encoder_SetCountsPerRev(&enc, 880.0f) == JIA_MOTOR_OK);
    CHECK_NEAR(enc.counts_per_rev, 880.0f, 1e-6f);
}

static void test_encoder_16bit_wrap_inversion_and_ms_wrap(void)
{
    jia_encoder_t enc;
    prepare_encoder(&s_htim3, TIM3, 65530u);

    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1040.0f, 0xFFFFFFF0u, 0u) == JIA_MOTOR_OK);
    s_htim3.counter = 20u; /* wraps through FFFF: +26 counts, not −65510 */
    CHECK(Jia_Encoder_Update(&enc, 0x00000020u) == JIA_MOTOR_OK); /* dt=48ms */
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 26);
    CHECK(Jia_Encoder_GetLastIntervalMs(&enc) == 48u);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), 31.25f, 1e-4f); /* 26*60000/(1040*48) */

    /* Inverted mounting: raw +26 must be reported as −26. */
    prepare_encoder(&s_htim3, TIM3, 65530u);
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1040.0f, 0u, 1u) == JIA_MOTOR_OK);
    s_htim3.counter = 20u;
    CHECK(Jia_Encoder_Update(&enc, 48u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == -26);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), -31.25f, 1e-4f);

    /* Downward wrap FFFF→raw shorter as a negative signed delta. */
    prepare_encoder(&s_htim3, TIM3, 5u);
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1000.0f, 0u, 0u) == JIA_MOTOR_OK);
    s_htim3.counter = 65531u; /* −10 counts modulo 65536 */
    CHECK(Jia_Encoder_Update(&enc, 100u) == JIA_MOTOR_OK);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == -10);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), -6.0f, 1e-4f);

    prepare_encoder(&s_htim3, TIM3, 0u);
    mock_hal_fail_encoder_start(1u);
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1000.0f, 0u, 0u) == JIA_MOTOR_ERR_TIMER);
    CHECK(enc.initialized == 0u);
    mock_hal_fail_encoder_start(0u);
}

static void test_pid_math_antiwindup_and_derivative(void)
{
    jia_speed_pid_t pid;
    float out = -1.0f;

    CHECK(Jia_SpeedPID_Init(NULL, 0.1f, 0.2f, 0.0f, 10.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Init(&pid, -0.1f, 0.2f, 0.0f, 10.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Init(&pid, 0.1f, -0.2f, 0.0f, 10.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Init(&pid, 0.1f, 0.2f, -0.1f, 10.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Init(&pid, 0.1f, 0.2f, 0.0f, 0.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Init(&pid, 0.1f, 0.2f, 0.0f, 60.1f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Update(&pid, 1.0f, 0.0f, 0.01f, &out) == JIA_MOTOR_ERR_NOT_READY);

    CHECK(Jia_SpeedPID_Init(&pid, 0.1f, 0.2f, 0.0f, 10.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedPID_Update(NULL, 1.0f, 0.0f, 0.01f, &out) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_SpeedPID_Update(&pid, 1.0f, 0.0f, 0.01f, NULL) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_SpeedPID_Update(&pid, 1.0f, 0.0f, 0.0f, &out) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedPID_Update(&pid, 1.0f, 0.0f, -0.1f, &out) == JIA_MOTOR_ERR_ARGUMENT);

    /* P=0.1*100=10, tentative I=0.2 → raw10.2>10 → clamp and hold integrator. */
    CHECK(Jia_SpeedPID_Update(&pid, 100.0f, 0.0f, 0.01f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, 10.0f, 1e-5f);
    CHECK_NEAR(pid.integral_percent, 0.0f, 1e-6f);
    CHECK_NEAR(pid.output_percent, 10.0f, 1e-5f);

    /* error10: P1, I accum0.2 → raw1.2, not saturated. */
    CHECK(Jia_SpeedPID_Update(&pid, 100.0f, 90.0f, 0.1f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, 1.2f, 1e-5f);
    CHECK_NEAR(pid.integral_percent, 0.2f, 1e-6f);

    /* Negative saturation and opposite sign integration. */
    CHECK(Jia_SpeedPID_Reset(&pid) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedPID_Update(&pid, -100.0f, 0.0f, 0.01f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, -10.0f, 1e-5f);
    CHECK_NEAR(pid.integral_percent, 0.0f, 1e-6f);
    CHECK(Jia_SpeedPID_Update(&pid, -100.0f, -90.0f, 0.1f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, -1.2f, 1e-5f);
    CHECK_NEAR(pid.integral_percent, -0.2f, 1e-6f);

    /* Unsaturated P+I: kp0.5 ki1; target10 measured2 error8, dt0.1 → 4+0.8=4.8 */
    CHECK(Jia_SpeedPID_Init(&pid, 0.5f, 1.0f, 0.0f, 60.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedPID_Update(&pid, 10.0f, 2.0f, 0.1f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, 4.8f, 1e-5f);
    CHECK_NEAR(pid.integral_percent, 0.8f, 1e-6f);

    /* Derivative acts on measurement and is skipped on first sample after reset. */
    CHECK(Jia_SpeedPID_Init(&pid, 0.0f, 0.0f, 1.0f, 60.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedPID_Update(&pid, 0.0f, 10.0f, 0.1f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, 0.0f, 1e-6f);
    CHECK(Jia_SpeedPID_Update(&pid, 0.0f, 0.0f, 0.1f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, 60.0f, 1e-4f); /* raw +100 clamped to configured +60 limit */
    CHECK(Jia_SpeedPID_Reset(&pid) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedPID_Update(&pid, 0.0f, 0.0f, 0.1f, &out) == JIA_MOTOR_OK);
    CHECK_NEAR(out, 0.0f, 1e-6f); /* previous-measurement memory cleared */

    CHECK(Jia_SpeedPID_InitInitial(&pid) == JIA_MOTOR_OK);
    CHECK_NEAR(pid.kp, JIA_SPEED_PID_INITIAL_KP, 1e-6f);
    CHECK_NEAR(pid.ki, JIA_SPEED_PID_INITIAL_KI, 1e-6f);
    CHECK_NEAR(pid.kd, JIA_SPEED_PID_INITIAL_KD, 1e-6f);
    CHECK_NEAR(pid.output_limit_percent, 60.0f, 1e-6f);
}

static void test_speed_loop_drive_channel_and_encoder_integration(void)
{
    jia_speed_loop_t loop_a;
    jia_speed_loop_t loop_b;
    jia_encoder_t enc;
    int16_t applied = 123;

    prepare_encoder(&s_htim3, TIM3, 0u);
    CHECK(Jia_SpeedLoop_Init(&loop_a, JIA_MOTOR_A, 0.1f, 0.0f, 0.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_Init(&loop_b, JIA_MOTOR_B, 0.1f, 0.0f, 0.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_Init(NULL, JIA_MOTOR_A, 0.1f, 0.0f, 0.0f) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedLoop_Init(&loop_a, JIA_MOTOR_CHANNEL_COUNT, 0.1f, 0.0f, 0.0f) ==
          JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedLoop_Init(&loop_a, JIA_MOTOR_A, -1.0f, 0.0f, 0.0f) == JIA_MOTOR_ERR_ARGUMENT);

    prepare_tim1();
    Jia_Motor_Disable(); /* previous test may have left the shared driver enabled */
    CHECK(Jia_SpeedLoop_Init(&loop_a, JIA_MOTOR_A, 0.1f, 0.0f, 0.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_SetTargetRPM(&loop_a, 100.0f) == JIA_MOTOR_OK);
    /* Not enabled yet → refuse to drive. */
    CHECK(Jia_SpeedLoop_Update(&loop_a, 0.0f, 0.01f, &applied) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(applied == 0);
    CHECK(Jia_Motor_Init(&s_htim1) == JIA_MOTOR_OK);
    Jia_Motor_Enable();

    CHECK(Jia_SpeedLoop_SetTargetRPM(&loop_a, 100.0f) == JIA_MOTOR_OK);
    CHECK_NEAR(Jia_SpeedLoop_GetTargetRPM(&loop_a), 100.0f, 1e-6f);

    /* error100 → 10% → +100‰ on A only. */
    CHECK(Jia_SpeedLoop_Update(&loop_a, 0.0f, 0.01f, &applied) == JIA_MOTOR_OK);
    CHECK(applied == 100);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 100u);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 0u);
    CHECK(gpio_b_has(GPIO_PIN_12) && gpio_b_clear(GPIO_PIN_13 | GPIO_PIN_10 | GPIO_PIN_11));
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 100);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == 0);

    /* B negative target: error −50 → −5% → −50‰ on B only, A unchanged. */
    CHECK(Jia_SpeedLoop_Init(&loop_b, JIA_MOTOR_B, 0.1f, 0.0f, 0.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_SetTargetRPM(&loop_b, -50.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_Update(&loop_b, 0.0f, 0.01f, &applied) == JIA_MOTOR_OK);
    CHECK(applied == -50);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_4) == 50u);
    CHECK(gpio_b_clear(GPIO_PIN_10) && gpio_b_has(GPIO_PIN_11));
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 100u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 100);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == -50);

    CHECK(Jia_SpeedLoop_Update(&loop_b, 0.0f, 0.0f, &applied) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedLoop_SetTargetRPM(&loop_b, NAN) == JIA_MOTOR_ERR_ARGUMENT);
    CHECK(Jia_SpeedLoop_UpdateWithEncoder(NULL, &enc, 0u, &applied) == JIA_MOTOR_ERR_NOT_READY);
    CHECK(Jia_SpeedLoop_UpdateWithEncoder(&loop_b, NULL, 0u, &applied) == JIA_MOTOR_ERR_NOT_READY);

    /* Stop B: target0, PID reset, only B zeroed. */
    CHECK(Jia_SpeedLoop_Stop(&loop_b, &applied) == JIA_MOTOR_OK);
    CHECK(applied == 0);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_B) == 0);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 100);
    CHECK_NEAR(Jia_SpeedLoop_GetTargetRPM(&loop_b), 0.0f, 1e-6f);

    /* End-to-end encoder → RPM → PID → motor compare. */
    CHECK(Jia_Encoder_Init(&enc, &s_htim3, 1000.0f, 0u, 0u) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_Init(&loop_a, JIA_MOTOR_A, 0.1f, 0.0f, 0.0f) == JIA_MOTOR_OK);
    CHECK(Jia_SpeedLoop_SetTargetRPM(&loop_a, 100.0f) == JIA_MOTOR_OK);
    /* First call establishes baseline, keeps existing command (100‰). */
    CHECK(Jia_SpeedLoop_UpdateWithEncoder(&loop_a, &enc, 1000u, &applied) == JIA_MOTOR_OK);
    CHECK(applied == 100);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 100u);
    /* At +100ms raw counter advances10 → RPM6. Error94 → 9.4% → +94‰. */
    s_htim3.counter = 10u;
    CHECK(Jia_SpeedLoop_UpdateWithEncoder(&loop_a, &enc, 1100u, &applied) == JIA_MOTOR_OK);
    CHECK_NEAR(Jia_Encoder_GetRPM(&enc), 6.0f, 1e-4f);
    CHECK(applied == 94);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 94u);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 94);
    /* Same timestamp: encoder ignores and loop holds command, no division by zero. */
    s_htim3.counter = 11u;
    CHECK(Jia_SpeedLoop_UpdateWithEncoder(&loop_a, &enc, 1100u, &applied) == JIA_MOTOR_OK);
    CHECK(applied == 94);
    CHECK(mock_hal_compare(&s_htim1, TIM_CHANNEL_1) == 94u);
    CHECK(Jia_Encoder_GetTotalCounts(&enc) == 10);

    /* Disabled motor: closed loop must refuse and leave outputs zeroed. */
    Jia_Motor_Disable();
    CHECK(Jia_SpeedLoop_UpdateWithEncoder(&loop_a, &enc, 1200u, &applied) ==
          JIA_MOTOR_ERR_NOT_READY);
    CHECK(applied == 0);
    CHECK(Jia_Motor_GetSignedDuty(JIA_MOTOR_A) == 0);
}

int main(void)
{
    test_motor_not_ready_and_bad_args();
    test_motor_init_safe_state_and_failure();
    test_signed_duty_a_and_b_independent();
    test_legacy_wrappers_and_global_disable();
    test_encoder_measurement_wrap_and_direction();
    test_encoder_16bit_wrap_inversion_and_ms_wrap();
    test_pid_math_antiwindup_and_derivative();
    test_speed_loop_drive_channel_and_encoder_integration();

    printf("jia_motor host tests: %d checks, %d failures\n", s_checks, s_failures);
    return (s_failures == 0) ? 0 : 1;
}
