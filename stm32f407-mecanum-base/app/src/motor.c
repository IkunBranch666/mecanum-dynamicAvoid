#include "motor.h"
#include "tim.h"

#if !defined(C26_HAND_ASSIST) || C26_HAND_ASSIST != 1
#error The motor driver must only be built for the dedicated assisted target.
#endif
#define PWM_PERIOD 4200
#define ASSIST_PWM_LIMIT 1200
#define MOTOR_SPEED_KP 800
#define MOTOR_SPEED_KD 400

typedef struct {
    float previous_error;
    int16_t pwm;
    int8_t direction;
} WheelPid;

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel_a;
    uint32_t channel_b;
} MotorChannels;

static TIM_HandleTypeDef *const encoder_timers[MOTOR_COUNT] = {
    &htim2, &htim3, &htim4, &htim5
};

static const MotorChannels pwm_channels[MOTOR_COUNT] = {
#if RF4_BOARD_F4C26
    {&htim1,  TIM_CHANNEL_1, TIM_CHANNEL_2},
    {&htim1,  TIM_CHANNEL_3, TIM_CHANNEL_4},
    {&htim12, TIM_CHANNEL_1, TIM_CHANNEL_2},
#else
    {&htim1,  TIM_CHANNEL_3, TIM_CHANNEL_4},
    {&htim12, TIM_CHANNEL_1, TIM_CHANNEL_2},
    {&htim1,  TIM_CHANNEL_1, TIM_CHANNEL_2},
#endif
    {&htim9,  TIM_CHANNEL_1, TIM_CHANNEL_2}
};

static WheelPid wheel_pid[MOTOR_COUNT];

static bool ready;

bool Motor_Ready(void)
{
    return ready;
}

void Motor_Init(void)
{
    /* TIM channels start with both compare registers at zero. Leave them
     * untouched on a partial HAL failure and refuse every unlock request. */
    ready = false;
    for (unsigned int i = 0; i < MOTOR_COUNT; ++i)
        if (HAL_TIM_Encoder_Start(encoder_timers[i], TIM_CHANNEL_ALL) != HAL_OK)
            return;
    for (unsigned int i = 0; i < MOTOR_COUNT; ++i)
    {
        const MotorChannels *p = &pwm_channels[i];
        if (HAL_TIM_PWM_Start(p->timer, p->channel_a) != HAL_OK ||
            HAL_TIM_PWM_Start(p->timer, p->channel_b) != HAL_OK)
            return;
    }
    ready = true;
    Motor_StopAll();
}

int16_t Motor_ReadEncoderTicks(MotorId motor)
{
    TIM_HandleTypeDef *timer = encoder_timers[motor];
    int16_t ticks = (int16_t)__HAL_TIM_GET_COUNTER(timer);
    __HAL_TIM_SET_COUNTER(timer, 0);
    return ticks;
}

int16_t Motor_UpdateSpeedPid(MotorId motor, float target, float measured)
{
    WheelPid *pid = &wheel_pid[motor];
    if (target == 0.0f)
    {
        *pid = (WheelPid){0};
        return 0;
    }

    int8_t direction = target > 0.0f ? 1 : -1;
    if (pid->direction != direction)
    {
        *pid = (WheelPid){0};
        pid->direction = direction;
    }

    float error = target - measured;
    float output = pid->pwm + MOTOR_SPEED_KP * error + MOTOR_SPEED_KD * (error - pid->previous_error);
    if (output > (float)ASSIST_PWM_LIMIT)
        output = (float)ASSIST_PWM_LIMIT;
    if (output < (float)-ASSIST_PWM_LIMIT)
        output = (float)-ASSIST_PWM_LIMIT;

    pid->previous_error = error;
    pid->pwm = (int16_t)output;
    return pid->pwm;
}

void Motor_SetPwm(MotorId motor, int16_t pwm)
{
    if (!ready)
        return;
    const MotorChannels *channels = &pwm_channels[motor];
    if (pwm > ASSIST_PWM_LIMIT)
        pwm = ASSIST_PWM_LIMIT;
    if (pwm < -ASSIST_PWM_LIMIT)
        pwm = -ASSIST_PWM_LIMIT;

    if (pwm > 0)
    {
        __HAL_TIM_SET_COMPARE(channels->timer, channels->channel_a, PWM_PERIOD);
        __HAL_TIM_SET_COMPARE(channels->timer, channels->channel_b, PWM_PERIOD - pwm);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(channels->timer, channels->channel_b, PWM_PERIOD);
        __HAL_TIM_SET_COMPARE(channels->timer, channels->channel_a, PWM_PERIOD + pwm);
    }
}

void Motor_StopAll(void)
{
    for (unsigned int motor = 0; motor < MOTOR_COUNT; ++motor)
    {
        wheel_pid[motor] = (WheelPid){0};
        Motor_SetPwm((MotorId)motor, 0);
    }
}
