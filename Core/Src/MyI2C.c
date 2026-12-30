/**
 * @file MyI2C.c
 * @brief HAL bit-banged I2C: PB8 = SCL, PB9 = SDA (open drain).
 *        Shared bus for OLED (0x78) and MPU6050 (0xD0).
 */
#include "main.h"
#include "MyI2C.h"

#define MYI2C_SCL_PORT   GPIOB
#define MYI2C_SCL_PIN    GPIO_PIN_8
#define MYI2C_SDA_PORT   GPIOB
#define MYI2C_SDA_PIN    GPIO_PIN_9

void MyI2C_W_SCL(uint8_t BitValue)
{
    HAL_GPIO_WritePin(MYI2C_SCL_PORT, MYI2C_SCL_PIN,
                      BitValue ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void MyI2C_W_SDA(uint8_t BitValue)
{
    HAL_GPIO_WritePin(MYI2C_SDA_PORT, MYI2C_SDA_PIN,
                      BitValue ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

uint8_t MyI2C_R_SDA(void)
{
    return (HAL_GPIO_ReadPin(MYI2C_SDA_PORT, MYI2C_SDA_PIN) == GPIO_PIN_SET) ? 1u : 0u;
}

void MyI2C_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;   /* open-drain needs pull-up to release SDA/SCL high */
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Pin   = MYI2C_SCL_PIN | MYI2C_SDA_PIN;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* Release the bus */
    MyI2C_W_SCL(1);
    MyI2C_W_SDA(1);
}

void MyI2C_Start(void)
{
    MyI2C_W_SDA(1);
    MyI2C_W_SCL(1);
    MyI2C_W_SDA(0);
    MyI2C_W_SCL(0);
}

void MyI2C_Stop(void)
{
    MyI2C_W_SDA(0);
    MyI2C_W_SCL(1);
    MyI2C_W_SDA(1);
}

void MyI2C_SendByte(uint8_t Byte)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        MyI2C_W_SDA(Byte & (0x80u >> i) ? 1u : 0u);
        MyI2C_W_SCL(1);
        MyI2C_W_SCL(0);
    }
}

uint8_t MyI2C_ReceiveByte(void)
{
    uint8_t i, Byte = 0x00u;
    MyI2C_W_SDA(1);
    for (i = 0; i < 8; i++)
    {
        MyI2C_W_SCL(1);
        if (MyI2C_R_SDA())
        {
            Byte |= (0x80u >> i);
        }
        MyI2C_W_SCL(0);
    }
    return Byte;
}

void MyI2C_SendAck(uint8_t AckBit)
{
    MyI2C_W_SDA(AckBit ? 1u : 0u);
    MyI2C_W_SCL(1);
    MyI2C_W_SCL(0);
}

uint8_t MyI2C_ReceiveAck(void)
{
    uint8_t AckBit;
    MyI2C_W_SDA(1);
    MyI2C_W_SCL(1);
    AckBit = MyI2C_R_SDA();
    MyI2C_W_SCL(0);
    return AckBit;
}
