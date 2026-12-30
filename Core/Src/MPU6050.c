/**
 * @file MPU6050.c
 * @brief MPU6050 driver over MyI2C (HAL bit-banged I2C, PB8/PB9).
 *        Gyro full scale ±2000 deg/s, Accel full scale ±2 g.
 */
#include "main.h"
#include "MPU6050.h"
#include "MyI2C.h"

#define MPU6050_ADDR_WRITE   0xD0u
#define MPU6050_ADDR_READ    0xD1u

static float AX, AY, AZ;
static float GX, GY, GZ;
static float temperature;

static void reg_write(uint8_t reg, uint8_t value)
{
    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR_WRITE);
    (void)MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    (void)MyI2C_ReceiveAck();
    MyI2C_SendByte(value);
    (void)MyI2C_ReceiveAck();
    MyI2C_Stop();
}

static void reg_read_bytes(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR_WRITE);
    (void)MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    (void)MyI2C_ReceiveAck();

    /* Repeated start for read */
    MyI2C_Start();
    MyI2C_SendByte(MPU6050_ADDR_READ);
    (void)MyI2C_ReceiveAck();
    for (i = 0; i < len; i++)
    {
        buf[i] = MyI2C_ReceiveByte();
        MyI2C_SendAck((i == (uint8_t)(len - 1u)) ? 1u : 0u);
    }
    MyI2C_Stop();
}

void APP_MPU6050_Init(void)
{
    MyI2C_Init();
    reg_write(0x6Bu, 0x80u);      /* reset */
    HAL_Delay(100);
    reg_write(0x6Bu, 0x00u);      /* wake up */
    reg_write(0x1Bu, 0x18u);      /* gyro ±2000 deg/s */
    reg_write(0x1Cu, 0x00u);      /* accel ±2 g */
}

void MPU6050_GetRaw(int16_t *ax, int16_t *ay, int16_t *az,
                    int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[14];
    reg_read_bytes(0x3Bu, buf, 14);

    *ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    *az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
    /* buf[6..7] = temperature */
    *gx = (int16_t)(((uint16_t)buf[8] << 8) | buf[9]);
    *gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    *gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);
}

void App_MPU6050_Update(void)
{
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    uint8_t tbuf[2];
    int16_t temp_raw;

    MPU6050_GetRaw(&ax_r, &ay_r, &az_r, &gx_r, &gy_r, &gz_r);
    AX = ax_r * 6.1035e-5f;
    AY = ay_r * 6.1035e-5f;
    AZ = az_r * 6.1035e-5f;
    GX = gx_r * 6.1035e-2f;
    GY = gy_r * 6.1035e-2f;
    GZ = gz_r * 6.1035e-2f;

    reg_read_bytes(0x41u, tbuf, 2);
    temp_raw = (int16_t)(((uint16_t)tbuf[0] << 8) | tbuf[1]);
    temperature = temp_raw / 340.0f + 36.53f;
}

float App_MPU6050_GetAX(void) { return AX; }
float App_MPU6050_GetAY(void) { return AY; }
float App_MPU6050_GetAZ(void) { return AZ; }
float App_MPU6050_Temperature(void) { return temperature; }
float App_MPU6050_GetGX(void) { return GX; }
float App_MPU6050_GetGY(void) { return GY; }
float App_MPU6050_GetGZ(void) { return GZ; }
