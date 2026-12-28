#include "app_mpu6050.h"
#include "i2c.h"
#include "Delay.h"

static float AX,AY,AZ;
static float temperature;
static float GX,GY,GZ;

static void reg_write(uint8_t reg, uint8_t value);
static uint8_t reg_read(uint8_t reg);

void APP_MPU6050_Init(void){
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO,ENABLE);//将I2C1重映射到PB8 PB9
	GPIO_PinRemapConfig(GPIO_Remap_I2C1,ENABLE);
	
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB,ENABLE);
	
	GPIO_InitTypeDef GPIO_Initstruct={0};
	
	GPIO_Initstruct.GPIO_Pin=GPIO_Pin_8|GPIO_Pin_9;
	GPIO_Initstruct.GPIO_Mode=GPIO_Mode_AF_OD;
	GPIO_Initstruct.GPIO_Speed=GPIO_Speed_2MHz;
	GPIO_Init(GPIOB,&GPIO_Initstruct);
	
	
//初始化I2C1时钟
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1,ENABLE);
	I2C_InitTypeDef I2C_Initstruct={0};
	I2C_Initstruct.I2C_ClockSpeed=400000;//I2C通信速度
	I2C_Initstruct.I2C_DutyCycle=I2C_DutyCycle_2;//占空比
	I2C_Initstruct.I2C_Mode=I2C_Mode_I2C;
	I2C_Initstruct.I2C_OwnAddress1=0x00;
	I2C_Initstruct.I2C_Ack=I2C_Ack_Enable;
	I2C_Initstruct.I2C_AcknowledgedAddress=I2C_AcknowledgedAddress_7bit;
	
	I2C_Init(I2C1,&I2C_Initstruct);
	I2C_Cmd(I2C1,ENABLE);
	
//设置MPU6050参数
	reg_write(0x6b,0x80);//复位
	Delay_ms(100);
	reg_write(0x6b,0x00);//关闭睡眠模式
	
	reg_write(0x1b,0x18);//陀螺仪量程，+-2000度/s
	reg_write(0x1c,0x00);//加速度计量程，+-2g
}
void App_MPU6050_Update(void){
	int16_t AX_raw=(int16_t)((reg_read(0x3b)<<8)|reg_read(0x3c));//AX原始数据
	int16_t AY_raw=(int16_t)((reg_read(0x3d)<<8)|reg_read(0x3e));//AY原始数据
	int16_t AZ_raw=(int16_t)((reg_read(0x3f)<<8)|reg_read(0x40));//AZ原始数据
	
	AX=AX_raw*6.1035e-5f;
	AY=AY_raw*6.1035e-5f;
	AZ=AZ_raw*6.1035e-5f;
	
	int16_t temperature_raw=(int16_t)((reg_read(0x41)<<8)|reg_read(0x42));//temp原始数据
	
	temperature=temperature_raw/340.0f+36.53f;
	
	int16_t GX_raw=(int16_t)((reg_read(0x43)<<8)|reg_read(0x44));//GX原始数据
	int16_t GY_raw=(int16_t)((reg_read(0x45)<<8)|reg_read(0x46));//GY原始数据
	int16_t GZ_raw=(int16_t)((reg_read(0x47)<<8)|reg_read(0x48));//GZ原始数据
	
	GX=GX_raw*6.1035e-2f;
	GY=GY_raw*6.1035e-2f;
	GZ=GZ_raw*6.1035e-2f;
}

float App_MPU6050_GetAX(void){
	return AX;
}
float App_MPU6050_GetAY(void){
	return AY;
}
float App_MPU6050_GetAZ(void){
	return AZ;
}

float App_MPU6050_Temperature(void){
	return temperature;
}

float App_MPU6050_GetGX(void){
	return GX;
}
float App_MPU6050_GetGY(void){
	return GY;
}
float App_MPU6050_GetGZ(void){
	return GZ;
}

static void reg_write(uint8_t reg, uint8_t value)//reg 要写入的寄存器地址，value 要写入的值
{
	uint8_t bytesToSend[]={reg,value};
	My_I2C_SendBytes(I2C1,0xd0,bytesToSend,2);
}

static uint8_t reg_read(uint8_t reg)//reg要读取到的寄存器地址
{
	uint8_t regValue=0;
	My_I2C_SendBytes(I2C1,0xd0,&reg,1);//发送寄存器地址
	My_I2C_ReceiveBytes(I2C1,0xd0,&regValue,1);
	return regValue;
}
