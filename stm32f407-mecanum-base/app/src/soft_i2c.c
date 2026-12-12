#include "soft_i2c.h"
#include "cmsis_os.h"
#include "main.h"

// 延时 用于等待应答时的超时判断 移植时需修改
void i2c_delay() // 每步的间隔 用于等待电平稳定和控制通讯速率
{
	delay_us(4);
    // unsigned char i;
    // i = 10;
    // while (--i)
    // {
    // }
}


/*******************************************************************************
 * 函 数 名       : i2c_start
 * 函数功能		 : 产生I2C起始信号
 * 输    入       : 无
 * 输    出    	 : 无
 *******************************************************************************/
void i2c_start(void)
{
    I2C_SDA_H();
    I2C_SCL_H();
    i2c_delay();

    I2C_SDA_L(); // 当SCL为高电平时，SDA由高变为低
    i2c_delay();
    I2C_SCL_L(); // 钳住I2C总线，准备发送或接收数据
}

/*******************************************************************************
 * 函 数 名         : i2c_stop
 * 函数功能		   : 产生I2C停止信号
 * 输    入         : 无
 * 输    出         : 无
 *******************************************************************************/
void i2c_stop(void)
{
    I2C_SCL_L();
    I2C_SDA_L();
    i2c_delay();
    I2C_SCL_H();
    i2c_delay();

    I2C_SDA_H(); // 当SCL为高电平时，SDA由低变为高
    i2c_delay();
}

/*******************************************************************************
 * 函 数 名         : i2c_ack
 * 函数功能		   : 产生ACK应答
 * 输    入         : 无
 * 输    出         : 无
 *******************************************************************************/
void i2c_ack(void)
{
    I2C_SDA_L(); // SDA为低电平
    i2c_delay();

    I2C_SCL_H();
    i2c_delay();
    I2C_SCL_L();
    I2C_SDA_H();
    i2c_delay();
}

/*******************************************************************************
 * 函 数 名         : i2c_nack
 * 函数功能		   : 产生NACK非应答
 * 输    入         : 无
 * 输    出         : 无
 *******************************************************************************/
void i2c_nack(void)
{
    I2C_SDA_H(); // SDA为高电平
    i2c_delay();

    I2C_SCL_H();
    i2c_delay();
    I2C_SCL_L();
    i2c_delay();
}

/*******************************************************************************
* 函 数 名         : i2c_wait_ack
* 函数功能		   : 等待应答信号到来
* 输    入         : 无
* 输    出         : 1，接收应答失败
                     0，接收应答成功
*******************************************************************************/
uint8_t i2c_wait_ack(void)
{
    I2C_SDA_H();
    i2c_delay();
    I2C_SCL_H();
    i2c_delay();
    /* ACK is sampled on the ninth clock. A missing slave leaves SDA high. */
    const uint8_t nack = I2C_SDA_Read() || !I2C_SCL_Read();
    I2C_SCL_L();
    i2c_delay();
    return nack;
}

/*******************************************************************************
 * 函 数 名         : i2c_write_byte
 * 函数功能		   : I2C发送一个字节
 * 输    入         : dat：发送一个字节
 * 输    出         : 无
 *******************************************************************************/
void i2c_write_byte(uint8_t dat)
{
    uint8_t i = 0;

    I2C_SCL_L();
    i2c_delay();
    for (i = 0; i < 8; i++) // 循环8次将一个字节传出，先传高再传低位
    {
        if ((dat & 0x80) > 0)
            I2C_SDA_H();
        else
            I2C_SDA_L();
        dat <<= 1;
        i2c_delay();
        I2C_SCL_H();
        i2c_delay();
        I2C_SCL_L();
        i2c_delay();
    }
}

/*******************************************************************************
 * 函 数 名         : i2c_read_byte
 * 函数功能		   : I2C读一个字节
 * 输    入         : ack = 1时，发送ACK，ack = 0，发送nACK
 * 输    出         : 应答或非应答
 *******************************************************************************/
uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i = 0, receive = 0;

    for (i = 0; i < 8; i++) // 循环8次将一个字节读出，先读高再传低位
    {
        I2C_SCL_H();
        i2c_delay();
        receive <<= 1;
        if (I2C_SDA_Read())
            receive++;
        I2C_SCL_L();
        i2c_delay();
    }
    if (!ack)
        i2c_nack();
    else
        i2c_ack();

    return receive;
}


/**
 * @brief  I2C 连续写寄存器
 * @param  dev_addr: 从机7位地址（如0x6A，函数自动处理读写方向）
 * @param  reg_addr: 起始寄存器地址
 * @param  buf:      数据缓冲区
 * @param  len:      写入字节数
 * @retval 0成功，1失败
 */
uint8_t I2C_WriteBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0 || !I2C_SDA_Read() || !I2C_SCL_Read())
        return 1;

    i2c_start();

    // 发送从机写地址
    i2c_write_byte(dev_addr & 0xFE);
    if (i2c_wait_ack() != 0)
    {
        i2c_stop();
        return 1;
    }

    // 发送起始寄存器地址
    i2c_write_byte(reg_addr);
    if (i2c_wait_ack() != 0)
    {
        i2c_stop();
        return 1;
    }

    // 连续写入数据
    for (uint8_t i = 0; i < len; i++)
    {
        i2c_write_byte(buf[i]);
        if (i2c_wait_ack() != 0)
        {
            i2c_stop();
            return 1;
        }
    }

    i2c_stop();
    return 0;
}

/**
 * @brief  I2C 连续读寄存器
 * @param  dev_addr: 从机7位地址（如0x6A，函数自动处理读写方向）
 * @param  reg_addr: 起始寄存器地址
 * @param  buf:      接收缓冲区
 * @param  len:      读取字节数
 * @retval 0成功，1失败
 */
uint8_t I2C_ReadBytes(uint8_t dev_addr, uint8_t reg_addr, uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0 || !I2C_SDA_Read() || !I2C_SCL_Read())
        return 1;

    i2c_start();

    // 发送从机写地址，指定寄存器
    i2c_write_byte(dev_addr & 0xFE);
    if (i2c_wait_ack() != 0)
    {
        i2c_stop();
        return 1;
    }

    i2c_write_byte(reg_addr);
    if (i2c_wait_ack() != 0)
    {
        i2c_stop();
        return 1;
    }

    // 重复起始，切换读方向
    i2c_start();
    i2c_write_byte(dev_addr | 0x01);
    if (i2c_wait_ack() != 0)
    {
        i2c_stop();
        return 1;
    }

    // 连续读取多字节
    // 注意：你的底层i2c_read_byte参数 ack=1 发ACK（继续读），ack=0 发NACK（结束）
    for (uint8_t i = 0; i < len; i++)
    {
        buf[i] = i2c_read_byte( (i == len - 1) ? 0 : 1 );
    }

    i2c_stop();
    return 0;
}
