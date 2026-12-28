#ifndef APP_MPU6050_H
#define APP_MPU6050_H

#include "stm32f10x.h"

void APP_MPU6050_Init(void);
void App_MPU6050_Update(void);

float App_MPU6050_GetAX(void);
float App_MPU6050_GetAY(void);
float App_MPU6050_GetAZ(void);

float App_MPU6050_Temperature(void);

float App_MPU6050_GetGX(void);
float App_MPU6050_GetGY(void);
float App_MPU6050_GetGZ(void);
#endif
