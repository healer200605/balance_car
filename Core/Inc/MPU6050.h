#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

/**
 * MPU6050 over the shared HAL software I2C (MyI2C.c, PB8/PB9).
 * Original APP_MPU6050_* API is preserved; raw integer access is added
 * for the balance control loop.
 */
void APP_MPU6050_Init(void);
void App_MPU6050_Update(void);

/* Raw 16-bit sensor registers (ax, ay, az, gx, gy, gz) */
void MPU6050_GetRaw(int16_t *ax, int16_t *ay, int16_t *az,
                    int16_t *gx, int16_t *gy, int16_t *gz);

float App_MPU6050_GetAX(void);
float App_MPU6050_GetAY(void);
float App_MPU6050_GetAZ(void);
float App_MPU6050_Temperature(void);
float App_MPU6050_GetGX(void);
float App_MPU6050_GetGY(void);
float App_MPU6050_GetGZ(void);

#endif
