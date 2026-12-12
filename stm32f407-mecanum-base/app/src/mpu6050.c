#include "mpu6050.h"
#include "soft_i2c.h"
#include "FreeRTOS.h"
#include "task.h"

enum {
    MPU6050_I2C_ADDRESS = 0x68,
    MPU6050_WHO_AM_I = 0x75,
    MPU6050_POWER_1 = 0x6B,
    MPU6050_POWER_2 = 0x6C,
    MPU6050_SAMPLE_DIVIDER = 0x19,
    MPU6050_FILTER = 0x1A,
    MPU6050_GYRO_RANGE = 0x1B,
    MPU6050_ACCEL_RANGE = 0x1C,
    MPU6050_ACCEL_X_HIGH = 0x3B,
    MPU6050_SAMPLE_MAX_AGE_MS = 100
};

/* The I2C helper takes a shifted address. Only the IMU task accesses the bus. */
static uint8_t device_address;
static Mpu6050Sample latest_sample;
static TickType_t latest_tick;
static Mpu6050Diagnostics current_diagnostics = {MPU6050_WAITING, {0xFFU, 0xFFU}};

static bool write_register(uint8_t reg, uint8_t value)
{
    return I2C_WriteBytes(device_address, reg, &value, 1U) == 0U;
}

static void set_status(Mpu6050Status status)
{
    taskENTER_CRITICAL();
    current_diagnostics.status = status;
    taskEXIT_CRITICAL();
}

bool Mpu6050_Init(void)
{
    Mpu6050Diagnostics probe = {MPU6050_NO_ACK, {0xFFU, 0xFFU}};
    for (unsigned int i = 0; i < 2U; ++i)
    {
        uint8_t id;
        const uint8_t address = (uint8_t)((MPU6050_I2C_ADDRESS + i) << 1);
        if (I2C_ReadBytes(address, MPU6050_WHO_AM_I, &id, 1U) != 0U)
            continue;
        probe.id[i] = id;
        if (id == MPU6050_I2C_ADDRESS)
        {
            device_address = address;
            probe.status = MPU6050_WAITING;
            break;
        }
        probe.status = MPU6050_UNEXPECTED_ID;
    }
    taskENTER_CRITICAL();
    current_diagnostics = probe;
    taskEXIT_CRITICAL();
    if (probe.status != MPU6050_WAITING)
        return false;

    if (!write_register(MPU6050_POWER_1, 0x80U))
    {
        set_status(MPU6050_CONFIG_ERROR);
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(100U));
    /* PLL, all axes on, 20 Hz low-pass filter, 100 Hz internal sample rate. */
    if (!write_register(MPU6050_POWER_1, 0x01U)
        || !write_register(MPU6050_POWER_2, 0x00U)
        || !write_register(MPU6050_FILTER, 0x04U)
        || !write_register(MPU6050_SAMPLE_DIVIDER, 9U)
        || !write_register(MPU6050_GYRO_RANGE, 0x10U)  /* +/-1000 degrees/s */
        || !write_register(MPU6050_ACCEL_RANGE, 0x00U)) /* +/-2 g */
    {
        set_status(MPU6050_CONFIG_ERROR);
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(50U));
    return true;
}

static int16_t read_i16(const uint8_t *bytes)
{
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

bool Mpu6050_Update(void)
{
    uint8_t data[14];
    if (I2C_ReadBytes(device_address, MPU6050_ACCEL_X_HIGH, data, sizeof(data)) != 0U)
    {
        set_status(MPU6050_READ_ERROR);
        return false;
    }

    Mpu6050Sample sample;
    for (unsigned int axis = 0; axis < 3U; ++axis)
    {
        sample.acceleration_mm_s2[axis] = (int16_t)(read_i16(&data[2U * axis]) * (9806.65f / 16384.0f));
        /* Acceleration occupies bytes 0-5, temperature 6-7 and gyro 8-13. */
        sample.angular_velocity_mrad_s[axis] = (int16_t)(read_i16(&data[8U + 2U * axis]) * (17.45329252f / 32.8f));
    }

    const TickType_t tick = xTaskGetTickCount();
    taskENTER_CRITICAL();
    latest_sample = sample;
    latest_tick = tick;
    current_diagnostics.status = MPU6050_READY;
    taskEXIT_CRITICAL();
    return true;
}

bool Mpu6050_GetSample(Mpu6050Sample *sample, Mpu6050Diagnostics *diagnostics)
{
    taskENTER_CRITICAL();
    *diagnostics = current_diagnostics;
    if (diagnostics->status == MPU6050_READY && xTaskGetTickCount() - latest_tick >= pdMS_TO_TICKS(MPU6050_SAMPLE_MAX_AGE_MS))
        diagnostics->status = MPU6050_SAMPLE_EXPIRED;
    const bool fresh = diagnostics->status == MPU6050_READY;
    if (fresh)
        *sample = latest_sample;
    taskEXIT_CRITICAL();
    return fresh;
}
