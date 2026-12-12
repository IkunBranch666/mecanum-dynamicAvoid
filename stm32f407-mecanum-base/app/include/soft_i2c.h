#ifndef MECANUM_BASE_SOFT_I2C_H
#define MECANUM_BASE_SOFT_I2C_H

#include "main.h"

#define I2C_SDA_H() (GPIOB->BSRR = (1 << 9))  //HAL_GPIO_WritePin(IIC_SDA_GPIO_Port,IIC_SDA_Pin,GPIO_PIN_SET)
#define I2C_SDA_L() (GPIOB->BSRR = (1 << (9 + 16))) //HAL_GPIO_WritePin(IIC_SDA_GPIO_Port,IIC_SDA_Pin,GPIO_PIN_RESET)
#define I2C_SDA_Read() ((GPIOB->IDR & (1 << 9)) ? 1 : 0) //HAL_GPIO_ReadPin(IIC_SDA_GPIO_Port,IIC_SDA_Pin)

#define I2C_SCL_H() (GPIOB->BSRR = (1 << 8)) //HAL_GPIO_WritePin(IIC_SCL_GPIO_Port,IIC_SCL_Pin,GPIO_PIN_SET)
#define I2C_SCL_Read() ((GPIOB->IDR & (1 << 8)) != 0U)
#define I2C_SCL_L() (GPIOB->BSRR = (1 << (8 + 16))) //HAL_GPIO_WritePin(IIC_SCL_GPIO_Port,IIC_SCL_Pin,GPIO_PIN_RESET)



void i2c_start(void);
void i2c_stop(void);
void i2c_ack(void);
void i2c_nack(void);
uint8_t i2c_wait_ack(void);
void i2c_write_byte(uint8_t dat);
uint8_t i2c_read_byte(uint8_t ack);
uint8_t I2C_WriteBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buf, uint8_t len);
uint8_t I2C_ReadBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buf, uint8_t len);

#endif
