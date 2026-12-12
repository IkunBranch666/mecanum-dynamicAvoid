#ifndef MECANUM_BASE_MPU6050_H
#define MECANUM_BASE_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t acceleration_mm_s2[3];
    int16_t angular_velocity_mrad_s[3];
} Mpu6050Sample;

typedef enum {
    MPU6050_WAITING,
    MPU6050_NO_ACK,
    MPU6050_UNEXPECTED_ID,
    MPU6050_CONFIG_ERROR,
    MPU6050_READ_ERROR,
    MPU6050_SAMPLE_EXPIRED,
    MPU6050_READY
} Mpu6050Status;

typedef struct {
    Mpu6050Status status;
    uint8_t id[2];
} Mpu6050Diagnostics;

bool Mpu6050_Init(void);
bool Mpu6050_Update(void);
bool Mpu6050_GetSample(Mpu6050Sample *sample, Mpu6050Diagnostics *diagnostics);

#endif
