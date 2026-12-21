#include "permit.h"
#include "battery.h"
#include <stdlib.h>
#include "chassis.h"
#include "FreeRTOS.h"
#include "gamepad.h"
#include "motor.h"
#include "task.h"

#define ENCODER_COUNTS_PER_REVOLUTION 1320.0f
#define ENCODER_SPEED_SCALE_HZ 41.5f
#define ENCODER_SPEED_PER_COUNT (3.1415926f * WHEEL_DIAMETER_M * ENCODER_SPEED_SCALE_HZ / ENCODER_COUNTS_PER_REVOLUTION)
#define YAW_LEVER_ARM_M (TRACK_WIDTH_M / 2 + WHEELBASE_M / 2)

#if RF4_BOARD_F4C26
#define TRACK_WIDTH_M 0.205f
#define WHEELBASE_M 0.225f
#define WHEEL_DIAMETER_M 0.08f
#else
#define TRACK_WIDTH_M 0.255f
#define WHEELBASE_M 0.228f
#define WHEEL_DIAMETER_M 0.097f
#endif

/* Limit the sum of translational and yaw contributions. This uniformly
 * scales the wheel targets and does not change the requested direction. */
#define ASSIST_WHEEL_MM_S 100
#define ASSIST_YAW_MRAD_S 350
#define STALL_MS 400U
#define STALL_TARGET_M_S 0.040f

#if !RF4_BOARD_F4C26
#error Hand assistance requires the F4C26 board configuration
#endif

#if RF4_BOARD_F4C26
static volatile ChassisMotionState motion_state = CHASSIS_MOTION_LOCKED;
#else
static volatile ChassisMotionState motion_state = CHASSIS_MOTION_SERIAL_ALLOWED;
#endif

static volatile ChassisVelocity target_velocity;
static volatile ChassisVelocity measured_velocity;
static bool watching[MOTOR_COUNT];
static uint32_t stationary_since[MOTOR_COUNT];

static bool power_valid(void)
{
    const BatterySample b = Battery_GetSample();
    return b.valid && b.percent > 0U;
}

static bool encoder_stalled(unsigned int i, float target, float measured, uint32_t now)
{
    if (measured != 0.0f || (target > -STALL_TARGET_M_S && target < STALL_TARGET_M_S))
    {
        watching[i] = false;
        return false;
    }
    if (!watching[i])
    {
        stationary_since[i] = now;
        watching[i] = true;
    }
    return now - stationary_since[i] >= STALL_MS;
}

static void stop_all(void)
{
    for (unsigned int i = 0; i < MOTOR_COUNT; ++i)
        watching[i] = false;
    Motor_StopAll();
}

static bool velocity_is_zero(ChassisVelocity velocity)
{
    return velocity.forward_mm_s == 0 && velocity.left_mm_s == 0 && velocity.yaw_mrad_s == 0;
}

/* The UART ISR and RTOS tasks share the targets and motion state. */
static void clear_target(void)
{
    target_velocity = (ChassisVelocity){0, 0, 0};
}

ChassisMotionState Chassis_GetMotionState(void)
{
    return motion_state;
}

void Chassis_LatchEmergencyStop(void)
{
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    motion_state = CHASSIS_MOTION_LOCKED;
    clear_target();
    Permit_Revoke();
    stop_all();
    __set_PRIMASK(interrupt_state);
}

bool Chassis_ReleaseEmergencyStop(void)
{
    if (!Motor_Ready() || !power_valid() || CHASSIS_STOP_ASSERTED())
        return false;
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const bool allowed = motion_state == CHASSIS_MOTION_LOCKED && Permit_BeginHand();
    if (allowed)
    {
        clear_target();
        motion_state = CHASSIS_MOTION_HAND_ONLY;
    }
    __set_PRIMASK(irq);
    return allowed;
}

bool Chassis_AllowSerialControl(void)
{
    return false; /* No serial motion mode in this build. */
}

void Chassis_SetTargetVelocity(int16_t forward_mm_s, int16_t left_mm_s, int16_t yaw_mrad_s)
{
    const ChassisVelocity command = {forward_mm_s, left_mm_s, yaw_mrad_s};
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    if (motion_state != CHASSIS_MOTION_LOCKED)
    {
        target_velocity = command;
    }
    __set_PRIMASK(interrupt_state);
}

void Chassis_SetSerialVelocity(int16_t forward_mm_s, int16_t left_mm_s, int16_t yaw_mrad_s,
                               bool from_primary)
{
    /* Legacy input cannot create or arm a velocity target. */
    (void)forward_mm_s;
    (void)left_mm_s;
    (void)yaw_mrad_s;
    (void)from_primary;
}

bool Chassis_SerialTimedOut(void)
{
    return false;
}

ChassisVelocity Chassis_GetMeasuredVelocity(void)
{
    taskENTER_CRITICAL();
    ChassisVelocity velocity = measured_velocity;
    taskEXIT_CRITICAL();
    return velocity;
}

void Chassis_ControlTick(void)
{
    Gamepad_CheckTimeout();

    const double wheel_a = -(Motor_ReadEncoderTicks(MOTOR_A) * ENCODER_SPEED_PER_COUNT);
    const double wheel_b = Motor_ReadEncoderTicks(MOTOR_B) * ENCODER_SPEED_PER_COUNT;
    const double wheel_c = -(Motor_ReadEncoderTicks(MOTOR_C) * ENCODER_SPEED_PER_COUNT);
    const double wheel_d = Motor_ReadEncoderTicks(MOTOR_D) * ENCODER_SPEED_PER_COUNT;

    const ChassisVelocity velocity = {
        (int16_t)(((wheel_a + wheel_b + wheel_c + wheel_d) / 4) * 1000),
        (int16_t)(((-wheel_a + wheel_b + wheel_c - wheel_d) / 4) * 1000),
        (int16_t)(((-wheel_a + wheel_b - wheel_c + wheel_d) / 4 / YAW_LEVER_ARM_M) * 1000)
    };
    taskENTER_CRITICAL();
    measured_velocity = velocity;
    taskEXIT_CRITICAL();

    if (motion_state == CHASSIS_MOTION_HAND_ONLY &&
        (!Motor_Ready() || !Permit_Ready() || CHASSIS_STOP_ASSERTED() || !power_valid()))
    {
        Gamepad_LatchEmergencyStop();
        return;
    }

    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const ChassisVelocity command = target_velocity;
    const bool follow = Permit_Allow(command);
    __set_PRIMASK(irq);
    if (!follow || velocity_is_zero(command))
    {
        stop_all();
        return;
    }

    const int yaw = command.yaw_mrad_s;
    const float peak = abs(command.forward_mm_s) + abs(command.left_mm_s)
                     + abs(yaw) * YAW_LEVER_ARM_M;
    float scale = peak > ASSIST_WHEEL_MM_S ? ASSIST_WHEEL_MM_S / peak : 1.0f;
    if (abs(yaw) * scale > ASSIST_YAW_MRAD_S)
        scale = (float)ASSIST_YAW_MRAD_S / abs(yaw);

    const float x = command.forward_mm_s * scale / 1000.0f;
    const float y = command.left_mm_s * scale / 1000.0f;
    const float rot = yaw * scale * YAW_LEVER_ARM_M / 1000.0f;
    const float targets[MOTOR_COUNT] = {x-y-rot, x+y+rot, x+y-rot, x-y+rot};
    const float actual[MOTOR_COUNT] = {(float)wheel_a,(float)wheel_b,(float)wheel_c,(float)wheel_d};
    const uint32_t now = HAL_GetTick();
    int16_t pwm[MOTOR_COUNT];
    for (unsigned int i = 0; i < MOTOR_COUNT; ++i)
    {
        if (encoder_stalled(i, targets[i], actual[i], now))
        {
            Gamepad_LatchEmergencyStop();
            return;
        }
        pwm[i] = Motor_UpdateSpeedPid((MotorId)i, targets[i], actual[i]);
    }

    /* The UART ISR may revoke or change the bitmap during PID computation.
     * Commit all four wheel outputs only after checking it a second time. */
    const uint32_t commit_irq = __get_PRIMASK();
    __disable_irq();
    if (motion_state == CHASSIS_MOTION_HAND_ONLY && !CHASSIS_STOP_ASSERTED()
        && target_velocity.forward_mm_s == command.forward_mm_s
        && target_velocity.left_mm_s == command.left_mm_s
        && target_velocity.yaw_mrad_s == command.yaw_mrad_s && Permit_Allow(command))
    {
        Motor_SetPwm(MOTOR_A, -pwm[MOTOR_A]);
        Motor_SetPwm(MOTOR_B,  pwm[MOTOR_B]);
        Motor_SetPwm(MOTOR_C, -pwm[MOTOR_C]);
        Motor_SetPwm(MOTOR_D,  pwm[MOTOR_D]);
    }
    else
    {
        stop_all();
    }
    __set_PRIMASK(commit_irq);
}
