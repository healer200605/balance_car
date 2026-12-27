/**
 * @file jia_motor.h
 * @brief 甲｜电机驱动与轮速：TB6612 A 通道的 PWM、方向和待机控制。
 *
 * 当前只实现已经实物验证过的 A 通道，使用 TIM1_CH1：
 *   PA8  -> PWMA (TIM1_CH1)
 *   PB12 -> AIN1
 *   PB13 -> AIN2
 *   PB14 -> STBY（两路共用；低电平关闭输出）
 *
 * TIM1 按本工程的 CubeMX 配置：HSI 8 MHz、PSC=71、ARR=999，
 * 因此 PWM 约为 111 Hz，比较值范围为 0..1000。
 *
 * B 通道的 PA11/PB10/PB11 仍是候选引脚，未写入本模块，避免擅自占用
 * 队友的资源。后续引脚确认后再按同一接口扩展 B 通道。
 */
#ifndef JIA_MOTOR_H
#define JIA_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

/** TIM1 计数器从 0 数到 999，共 1000 个计数；本工程用 1/1000 作为占空比单位。 */
#define JIA_MOTOR_COMPARE_MAX          1000u

/**
 * @brief 12 V 电池供电时，7.4 V 额定电机的 PWM 上限为 60%。
 *
 * 限幅放在驱动接口内部，调用者即使传入更大的值也只会输出 600/1000。
 * 如果以后更换供电或电机，必须先重新计算安全上限，不要直接删除限幅。
 */
#define JIA_MOTOR_MAX_DUTY_PERCENT     60u

/** @brief 电机方向；方向对应关系以当前 A 通道实物接线为准。 */
typedef enum
{
    JIA_MOTOR_DIR_FORWARD = 0,  /**< AIN1=1, AIN2=0：当前 A 通道的正转方向。 */
    JIA_MOTOR_DIR_REVERSE = 1   /**< AIN1=0, AIN2=1：反转。 */
} jia_motor_dir_t;

/** @brief 驱动接口返回状态。 */
typedef enum
{
    JIA_MOTOR_OK = 0,             /**< 操作成功。 */
    JIA_MOTOR_ERR_ARGUMENT = 1,   /**< 参数无效或不是预期的 TIM1。 */
    JIA_MOTOR_ERR_NOT_READY = 2,  /**< 尚未成功初始化。 */
    JIA_MOTOR_ERR_TIMER = 3       /**< HAL 启动 PWM 失败。 */
} jia_motor_status_t;

/**
 * @brief 初始化 A 通道：先保持待机，再启动 TIM1_CH1 PWM 并打开主输出。
 *
 * @param htim 指向 CubeMX 已初始化的 TIM1 句柄（本工程为 &htim1）。
 *             模块只接管 TIM1_CH1 的比较值；PWM 频率、GPIO 和 AFIO 仍由
 *             CubeMX 生成的初始化代码负责。
 *
 * @note 初始化和重新初始化都会把占空比清零并拉低 STBY。
 *       本函数只准备外设，不会让电机转动。
 */
jia_motor_status_t Jia_Motor_Init(TIM_HandleTypeDef *htim);

/**
 * @brief 在锁定/待机状态下设置方向。
 *
 * @param direction JIA_MOTOR_DIR_FORWARD 或 JIA_MOTOR_DIR_REVERSE。
 * @return 成功返回 JIA_MOTOR_OK；方向参数无效返回 JIA_MOTOR_ERR_ARGUMENT。
 *
 * @note 建议在占空比为 0 或 Disable 状态调用，不要在高速运行时直接反向。
 */
jia_motor_status_t Jia_Motor_SetDirection(jia_motor_dir_t direction);

/**
 * @brief 设置 PWM 占空比；超过 60% 的请求会被限幅到 60%。
 *
 * 占空比与 STBY 相互独立：
 *   - Disable 后请求值被清零，不会在下次 Enable 时自动加速到旧值；
 *   - Enable 只负责使能输出，首次上电默认占空比为 0。
 */
void Jia_Motor_SetDutyPercent(uint8_t percent);

/** @brief 返回当前实际请求的占空比（已经限幅），单位 %。 */
uint8_t Jia_Motor_GetDutyPercent(void);

/**
 * @brief 拉高 STBY 使能 A 通道输出。
 *
 * 仅在初始化成功后生效。使能时 PWM 占空比和方向沿用当前设置，
 * 初始化或 Disable 之后占空比为 0，因此不会一使能就转动。
 */
void Jia_Motor_Enable(void);

/**
 * @brief 紧急关闭：立即拉低 STBY，清零比较值并释放两路方向输入。
 *
 * 该操作同时关闭共用 STBY 的 B 通道输出。要恢复输出须重新设置
 * 方向和占空比，再调用 Jia_Motor_Enable。
 */
void Jia_Motor_Disable(void);

/** @brief 模块是否已初始化成功（1=是，0=否）。 */
uint8_t Jia_Motor_IsInitialized(void);

/** @brief 当前是否处于使能状态（1=使能，0=待机或未初始化）。 */
uint8_t Jia_Motor_IsEnabled(void);

#ifdef __cplusplus
}
#endif

#endif /* JIA_MOTOR_H */
