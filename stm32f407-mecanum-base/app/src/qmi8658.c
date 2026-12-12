#include "qmi8658.h"
#include "soft_i2c.h"

#define M_PI			(3.14159265358979323846f)
#define ONE_G			(9.807f)
#define QFABS(x)		(((x)<0.0f)?(-1.0f*(x)):(x))

/* 全局设备状态 */
static qmi8658_state g_imu;

imu_data_t imu_data = {0};

/* 写单个寄存器 */
unsigned char qmi8658_write_reg(unsigned char reg, unsigned char value)
{
	return I2C_WriteBytes(g_imu.slave << 1, reg, &value, 1);
}

/* 连续写多个寄存器 */
unsigned char qmi8658_write_regs(unsigned char reg, unsigned char *value, unsigned char len)
{
	return I2C_WriteBytes(g_imu.slave << 1, reg, value, len);
}

/* 连续读多个寄存器，带重试 */
unsigned char qmi8658_read_reg(unsigned char reg, unsigned char* buf, unsigned short len)
{
	return I2C_ReadBytes(g_imu.slave << 1, reg, buf, len);
}


/* -------------------------- 轴方向转换 -------------------------- */

void qmi8658_axis_convert(float data_a[3], float data_g[3], int layout)
{
	float raw[3], raw_g[3];
	raw[0] = data_a[0];
	raw[1] = data_a[1];
	raw_g[0] = data_g[0];
	raw_g[1] = data_g[1];

	if(layout >=4 && layout <= 7)
	{
		data_a[2] = -data_a[2];
		data_g[2] = -data_g[2];
	}

	if(layout%2)
	{
		data_a[0] = raw[1];
		data_a[1] = raw[0];
		data_g[0] = raw_g[1];
		data_g[1] = raw_g[0];
	}

	if((layout==1)||(layout==2)||(layout==4)||(layout==7))
	{
		data_a[0] = -data_a[0];
		data_g[0] = -data_g[0];
	}
	if((layout==2)||(layout==3)||(layout==6)||(layout==7))
	{
		data_a[1] = -data_a[1];
		data_g[1] = -data_g[1];
	}
}


/* -------------------------- 传感器配置 -------------------------- */

/* 配置加速度计：量程、采样率、低通、自检 */
void qmi8658_config_acc(enum qmi8658_AccRange range, 
                        enum qmi8658_AccOdr odr, 
                        enum qmi8658_LpfConfig lpfEnable, 
                        enum qmi8658_StConfig stEnable)
{
	unsigned char ctl_data;

	switch(range)
	{
		case Qmi8658AccRange_2g:  g_imu.ssvt_a = (1<<14); break;
		case Qmi8658AccRange_4g:  g_imu.ssvt_a = (1<<13); break;
		case Qmi8658AccRange_8g:  g_imu.ssvt_a = (1<<12); break;
		case Qmi8658AccRange_16g: g_imu.ssvt_a = (1<<11); break;
		default: 
			range = Qmi8658AccRange_8g;
			g_imu.ssvt_a = (1<<12);
	}

	ctl_data = (unsigned char)range | (unsigned char)odr;
	if(stEnable == Qmi8658St_Enable) ctl_data |= 0x80;
	qmi8658_write_reg(Qmi8658Register_Ctrl2, ctl_data);

	/* 配置低通滤波器 */
	qmi8658_read_reg(Qmi8658Register_Ctrl5, &ctl_data, 1);
	ctl_data &= 0xf0;
	if(lpfEnable == Qmi8658Lpf_Enable)
	{
		ctl_data |= A_LSP_MODE_3;
		ctl_data |= 0x01;
	}
	else
	{
		ctl_data &= ~0x01;
	}
	qmi8658_write_reg(Qmi8658Register_Ctrl5, ctl_data);
}

/* 配置陀螺仪：量程、采样率、低通、自检 */
void qmi8658_config_gyro(enum qmi8658_GyrRange range, 
                         enum qmi8658_GyrOdr odr, 
                         enum qmi8658_LpfConfig lpfEnable, 
                         enum qmi8658_StConfig stEnable)
{
	unsigned char ctl_data;

	switch (range)
	{
		case Qmi8658GyrRange_16dps:    g_imu.ssvt_g = 2048; break;			
		case Qmi8658GyrRange_32dps:    g_imu.ssvt_g = 1024; break;
		case Qmi8658GyrRange_64dps:    g_imu.ssvt_g = 512;  break;
		case Qmi8658GyrRange_128dps:   g_imu.ssvt_g = 256;  break;
		case Qmi8658GyrRange_256dps:   g_imu.ssvt_g = 128;  break;
		case Qmi8658GyrRange_512dps:   g_imu.ssvt_g = 64;   break;
		case Qmi8658GyrRange_1024dps:  g_imu.ssvt_g = 32;   break;
		case Qmi8658GyrRange_2048dps:  g_imu.ssvt_g = 16;   break;
		default: 
			range = Qmi8658GyrRange_512dps;
			g_imu.ssvt_g = 64;
			break;
	}

	ctl_data = (unsigned char)range | (unsigned char)odr;
	if(stEnable == Qmi8658St_Enable) ctl_data |= 0x80;
	qmi8658_write_reg(Qmi8658Register_Ctrl3, ctl_data);

	/* 配置低通滤波器 */
	qmi8658_read_reg(Qmi8658Register_Ctrl5, &ctl_data, 1);
	ctl_data &= 0x0f;
	if(lpfEnable == Qmi8658Lpf_Enable)
	{
		ctl_data |= G_LSP_MODE_3;
		ctl_data |= 0x10;
	}
	else
	{
		ctl_data &= ~0x10;
	}
	qmi8658_write_reg(Qmi8658Register_Ctrl5, ctl_data);
}


/* -------------------------- 状态与数据读取 -------------------------- */

/* 读取中断状态寄存器 */
unsigned char qmi8658_readStatusInt(void)
{
	unsigned char status_int;
	qmi8658_read_reg(Qmi8658Register_StatusInt, &status_int, 1);
	return status_int;
}

/* 读取状态寄存器0 */
unsigned char qmi8658_readStatus0(void)
{
	unsigned char status0;
	qmi8658_read_reg(Qmi8658Register_Status0, &status0, 1);
	return status0;
}

/* 读取状态寄存器1 */
unsigned char qmi8658_readStatus1(void)
{
	unsigned char status1;
	qmi8658_read_reg(Qmi8658Register_Status1, &status1, 1);
	return status1;
}

/* 读取芯片温度，单位摄氏度 */
float qmi8658_readTemp(void)
{
	unsigned char buf[2];
	short temp = 0;
	qmi8658_read_reg(Qmi8658Register_Tempearture_L, buf, 2);
	temp = ((short)buf[1]<<8) | buf[0];
	return (float)temp / 256.0f;
}

/* 读取时间戳 */
void qmi8658_read_timestamp(unsigned int *tim_count)
{
	unsigned char buf[3];
	unsigned int timestamp;
	if(tim_count)
	{
		qmi8658_read_reg(Qmi8658Register_Timestamp_L, buf, 3);
		timestamp = (unsigned int)(((unsigned int)buf[2]<<16)|((unsigned int)buf[1]<<8)|buf[0]);
		if(timestamp > g_imu.timestamp)
			g_imu.timestamp = timestamp;
		else
			g_imu.timestamp = (timestamp + 0x1000000 - g_imu.timestamp);
		*tim_count = g_imu.timestamp;		
	}
}

/* 读取原始传感器数据并转换为物理量 */
void qmi8658_read_sensor_data(float acc[3], float gyro[3])
{
	unsigned char buf_reg[12];
	short raw_acc_xyz[3];
	short raw_gyro_xyz[3];

	qmi8658_read_reg(Qmi8658Register_Ax_L, buf_reg, 12);

	raw_acc_xyz[0] = (short)((buf_reg[1]<<8) | buf_reg[0]);
	raw_acc_xyz[1] = (short)((buf_reg[3]<<8) | buf_reg[2]);
	raw_acc_xyz[2] = (short)((buf_reg[5]<<8) | buf_reg[4]);

	raw_gyro_xyz[0] = (short)((buf_reg[7]<<8) | buf_reg[6]);
	raw_gyro_xyz[1] = (short)((buf_reg[9]<<8) | buf_reg[8]);
	raw_gyro_xyz[2] = (short)((buf_reg[11]<<8) | buf_reg[10]);

	/* 加速度：单位 m/s? */
	acc[0] = (float)(raw_acc_xyz[0] * ONE_G) / g_imu.ssvt_a;
	acc[1] = (float)(raw_acc_xyz[1] * ONE_G) / g_imu.ssvt_a;
	acc[2] = (float)(raw_acc_xyz[2] * ONE_G) / g_imu.ssvt_a;

	/* 陀螺仪：单位 rad/s */
	gyro[0] = (float)(raw_gyro_xyz[0] * M_PI) / (g_imu.ssvt_g * 180);
	gyro[1] = (float)(raw_gyro_xyz[1] * M_PI) / (g_imu.ssvt_g * 180);
	gyro[2] = (float)(raw_gyro_xyz[2] * M_PI) / (g_imu.ssvt_g * 180);
}

/* 读取原始传感器数据 */
void qmi8658_read_data_test(short acc[3], short gyro[3])
{
	unsigned char buf_reg[12];

	qmi8658_read_reg(Qmi8658Register_Ax_L, buf_reg, 12);

	acc[0] = (short)((buf_reg[1]<<8) | buf_reg[0]);
	acc[1] = (short)((buf_reg[3]<<8) | buf_reg[2]);
	acc[2] = (short)((buf_reg[5]<<8) | buf_reg[4]);

	gyro[0] = (short)((buf_reg[7]<<8) | buf_reg[6]);
	gyro[1] = (short)((buf_reg[9]<<8) | buf_reg[8]);
	gyro[2] = (short)((buf_reg[11]<<8) | buf_reg[10]);
}

/**
 * @brief  读取最新的加速度+陀螺仪数据
 * @retval 1=有新数据，0=无新数据（未就绪）
 * @note   无新数据时不修改输入缓冲区，保证不会拿到旧缓存
 */
unsigned char qmi8658_read_xyz(float acc[3], float gyro[3])
{
	unsigned char status;
	qmi8658_read_reg(Qmi8658Register_Status0, &status, 1);
	
	if(status & 0x03) // 数据就绪
	{
		qmi8658_read_sensor_data(acc, gyro);
		
		/* 保存最新值到全局结构体 */
		g_imu.imu[0] = acc[0];
		g_imu.imu[1] = acc[1];
		g_imu.imu[2] = acc[2];
		g_imu.imu[3] = gyro[0];
		g_imu.imu[4] = gyro[1];
		g_imu.imu[5] = gyro[2];
		return 1;
	}
	else
	{
		/* 保存最新值到全局结构体 */
		acc[0]=g_imu.imu[0];
		acc[1]=g_imu.imu[1];
		acc[2]=g_imu.imu[2];
		gyro[0]=g_imu.imu[3];
		gyro[1]=g_imu.imu[4];
		gyro[2]=g_imu.imu[5];
	}
	return 0;
}


/* -------------------------- 使能与初始化 -------------------------- */

/* 使能/关闭传感器 */
void qmi8658_enableSensors(unsigned char enableFlags)
{
	qmi8658_write_reg(Qmi8658Register_Ctrl7, enableFlags);
	g_imu.cfg.enSensors = enableFlags & 0x03;
	delay_us(1000);
}

/* 打印所有控制寄存器（调试用） */
void qmi8658_dump_reg(void)
{
	unsigned char read_data[8];
	qmi8658_read_reg(Qmi8658Register_Ctrl1, read_data, 8);
	qmi8658_log("Ctrl1[0x%x]\nCtrl2[0x%x]\nCtrl3[0x%x]\nCtrl4[0x%x]\nCtrl5[0x%x]\nCtrl6[0x%x]\nCtrl7[0x%x]\nCtrl8[0x%x]\n",
					read_data[0],read_data[1],read_data[2],read_data[3],
					read_data[4],read_data[5],read_data[6],read_data[7]);	
}

/* 默认配置：正常模式，加速度+陀螺仪同时开启 */
void qmi8658_config_reg(unsigned char low_power)
{
	qmi8658_enableSensors(QMI8658_DISABLE_ALL);
	if(low_power)
	{
		g_imu.cfg.enSensors = QMI8658_ACC_ENABLE;
		g_imu.cfg.accRange = Qmi8658AccRange_8g;
		g_imu.cfg.accOdr = Qmi8658AccOdr_LowPower_21Hz;
		g_imu.cfg.gyrRange = Qmi8658GyrRange_1024dps;
		g_imu.cfg.gyrOdr = Qmi8658GyrOdr_250Hz;
	}
	else
	{		
		g_imu.cfg.enSensors = QMI8658_ACCGYR_ENABLE;
		g_imu.cfg.accRange = Qmi8658AccRange_8g;
		g_imu.cfg.accOdr = Qmi8658AccOdr_250Hz;
		g_imu.cfg.gyrRange = Qmi8658GyrRange_1024dps;
		g_imu.cfg.gyrOdr = Qmi8658GyrOdr_250Hz;
	}
	
	if(g_imu.cfg.enSensors & QMI8658_ACC_ENABLE)
	{
		qmi8658_config_acc(g_imu.cfg.accRange, g_imu.cfg.accOdr, Qmi8658Lpf_Disable, Qmi8658St_Disable);
	}
	if(g_imu.cfg.enSensors & QMI8658_GYR_ENABLE)
	{
		qmi8658_config_gyro(g_imu.cfg.gyrRange, g_imu.cfg.gyrOdr, Qmi8658Lpf_Disable, Qmi8658St_Disable);
	}
}

void qmi8658_on_demand_cali(void)
{
//	printf("qmi8658_on_demand_cali start\n");
	qmi8658_write_reg(Qmi8658Register_Reset, 0xb0);
	HAL_Delay(20);
	qmi8658_write_reg(Qmi8658Register_Ctrl9, (unsigned char)qmi8658_Ctrl9_Cmd_On_Demand_Cali);
	HAL_Delay(2200);	// delay 2000ms above
	qmi8658_write_reg(Qmi8658Register_Ctrl9, (unsigned char)qmi8658_Ctrl9_Cmd_NOP);
	HAL_Delay(100);	// delay
//	printf("qmi8658_on_demand_cali done\n");
}

/* 读取芯片ID，自动探测从机地址 */
unsigned char qmi8658_get_id(void)
{
	unsigned char chip_id = 0x00;
	unsigned char revision_id = 0x00;
	unsigned char slave_addr[2] = {QMI8658_SLAVE_ADDR_L, QMI8658_SLAVE_ADDR_H};
	unsigned char i = 0;
	int retry = 0;

	while(i < 2)
	{
		g_imu.slave = slave_addr[i];
		retry = 0;
		while((chip_id != 0x05) && (retry++ < 5))
		{
			qmi8658_read_reg(Qmi8658Register_WhoAmI, &chip_id, 1);
		}
		if(chip_id == 0x05)
		{
			qmi8658_on_demand_cali();


			/* 读取版本号 */
			qmi8658_read_reg(Qmi8658Register_Revision, &revision_id, 1);

			// 开启地址自动递增 + 配置中断引脚
			qmi8658_write_reg(Qmi8658Register_Ctrl1, 0x60|QMI8658_INT2_ENABLE|QMI8658_INT1_ENABLE);
			qmi8658_write_reg(Qmi8658Register_Ctrl7, 0x00);
			qmi8658_write_reg(Qmi8658Register_Ctrl8, 0xc0);
			break;
		}
		i++;
	}
	return chip_id;
}

/* 初始化入口 */
unsigned char qmi8658_init(void)
{
	
	if(qmi8658_get_id() == 0x05)
	{
		qmi8658_config_reg(0);
		qmi8658_enableSensors(g_imu.cfg.enSensors);
		qmi8658_dump_reg();
		
		return 1;
	}
	else
	{
		return 0;
	}
}
