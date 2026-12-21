#ifndef MECANUM_BASE_MOTOR_H
#define MECANUM_BASE_MOTOR_H

#include "main.h"
#include <stdbool.h>

typedef enum {
    MOTOR_A,
    MOTOR_B,
    MOTOR_C,
    MOTOR_D,
    MOTOR_COUNT
} MotorId;

void Motor_Init(void);
bool Motor_Ready(void);
int16_t Motor_ReadEncoderTicks(MotorId motor);
int16_t Motor_UpdateSpeedPid(MotorId motor, float target, float measured);
void Motor_SetPwm(MotorId motor, int16_t pwm);
void Motor_StopAll(void);

#endif
