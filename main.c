#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "MPU6050.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "BlueSerial.h"
#include "PID.h"
#include <math.h>



int16_t AX, AY, AZ, GX, GY, GZ;
uint8_t TimerErrorFlag;
uint16_t TimerCount;

float AngleAcc;//存储加速度计计算得到的俯仰角
float AngleGyro;//存储角速度积分得到的角度
float Angle;//滤波后得到的稳定角度

uint8_t keyNum,RunFlag;

int16_t LeftPWM,RightPWM;
int16_t AvePWM,DifPWM;

float Leftspeed,Rightspeed;
float Avespeed,Difspeed;

PID_t AnglePID={
	.Kp=5,
	.Ki=0.1,
	.Kd=3,
	
	.OutMax=100,
	.OutMin=-100,
};

PID_t SpeedPID={
	.Kp=0,
	.Ki=0,
	.Kd=0,
	
	.OutMax=20,
	.OutMin=-20,//角度环最大目标倾角范围
};

int main(void)
{
	OLED_Init();
	MPU6050_Init();
	LED_Init();
	Key_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();

	
	Timer_Init();
	
	while (1)
	{
		if(RunFlag){LED_ON();}else{LED_OFF();}
		keyNum=Key_GetNum();
		if(keyNum==1){
			if(RunFlag==0){
		        PID_Init(&AnglePID);
		        RunFlag=1;
			}
		}//k1控制启停
		
		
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

void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count0,Count1;
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		
		Key_Tick();
		
		Count0++;
		if(Count0>=10){
			Count0=0;
			MPU6050_GetData(&AX, &AY, &AZ, &GX, &GY, &GZ);
		
		AngleAcc=-atan2(AX,AZ)/3.14159*180;
		
		AngleGyro=Angle+GY/32768.0*2000*0.01;
		
		float Alpha=0.01;
		Angle=Alpha*AngleAcc+(1-Alpha)*AngleGyro;
		
		if(Angle>50||Angle<-50){
			RunFlag=0;
		}
			
		if(RunFlag){
			
			AnglePID.Actual=Angle;
			PID_Update(&AnglePID);
			AvePWM=AnglePID.Out;
			
			LeftPWM=AvePWM+DifPWM/2;
			RightPWM=AvePWM-DifPWM/2;
			
			if(LeftPWM>100){LeftPWM=100;}else if(LeftPWM<-100){LeftPWM=-100;}
			if(RightPWM>100){RightPWM=100;}else if(RightPWM<-100){RightPWM=-100;}
		    Motor_SetPWM(1,LeftPWM);
			Motor_SetPWM(2,RightPWM);
		}
		else{
			Motor_SetPWM(1,0);
			Motor_SetPWM(2,0);
		}
		Count1++;
		if(Count1>=50)
		{
			Count1=0;
			Leftspeed=Encoder_Get(1)/44.0/0.05/9.27666;//编码器极数，周期，减速比
			Rightspeed=Encoder_Get(2)/44.0/0.05/9.27666;
			
			Avespeed=(Leftspeed+Rightspeed)/2.0;
			Difspeed=Leftspeed-Rightspeed;
			
			if(RunFlag){
				SpeedPID.Actual=Avespeed;
				PID_Update(&SpeedPID);
				AnglePID.Target=SpeedPID.Out;
		}
		
		
		
		if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
		{
			TimerErrorFlag = 1;
			TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
		}
		TimerCount = TIM_GetCounter(TIM1);
	}
}
}
}	
