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

#define MAX_FORWARD_MM_S 1500
#define MAX_LEFT_MM_S 1200
#define MAX_YAW_MRAD_S 6280

#define SERIAL_ARM_WINDOW_MS 15000U

#if RF4_BOARD_F4C26
static volatile ChassisMotionState motion_state = CHASSIS_MOTION_LOCKED;
#else
static volatile ChassisMotionState motion_state = CHASSIS_MOTION_SERIAL_ALLOWED;
#endif

static volatile ChassisVelocity target_velocity;
static volatile ChassisVelocity measured_velocity;
static uint32_t last_serial_command_ms;
static bool serial_velocity_active;
static volatile bool serial_timed_out;
static uint32_t serial_idle_at;
static bool serial_idle_seen;

static int16_t limit_speed(int16_t speed, int16_t limit)
{
    if (speed > limit)
        return limit;
    if (speed < -limit)
        return -limit;
    return speed;
}

static bool velocity_is_zero(ChassisVelocity velocity)
{
    return velocity.forward_mm_s == 0 && velocity.left_mm_s == 0 && velocity.yaw_mrad_s == 0;
}

/* The UART ISR and RTOS tasks share the targets and motion state. */
static void clear_target(void)
{
    target_velocity = (ChassisVelocity){0, 0, 0};
    serial_velocity_active = false;
}

static void check_serial_timeout(uint32_t now)
{
    if (serial_velocity_active && now - last_serial_command_ms >= CHASSIS_SERIAL_TIMEOUT_MS)
    {
        clear_target();
        serial_timed_out = true;
#if RF4_BOARD_F4C26
        motion_state = CHASSIS_MOTION_HAND_ONLY;
        serial_idle_seen = false;
#endif
    }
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
    serial_idle_seen = false;
    __set_PRIMASK(interrupt_state);
}

void Chassis_ReleaseEmergencyStop(void)
{
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    if (motion_state == CHASSIS_MOTION_LOCKED)
    {
        clear_target();
        serial_idle_seen = false;
        serial_timed_out = false;
        motion_state = CHASSIS_MOTION_HAND_ONLY;
    }
    __set_PRIMASK(interrupt_state);
}

bool Chassis_AllowSerialControl(void)
{
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    const uint32_t idle_age = HAL_GetTick() - serial_idle_at;
    const bool allowed = motion_state == CHASSIS_MOTION_HAND_ONLY && serial_idle_seen
        && idle_age >= CHASSIS_SERIAL_TIMEOUT_MS && idle_age < SERIAL_ARM_WINDOW_MS
        && velocity_is_zero(target_velocity) && !Gamepad_HasDriveControl();
    if (allowed)
    {
        serial_idle_seen = false;
        serial_timed_out = false;
        motion_state = CHASSIS_MOTION_SERIAL_ALLOWED;
    }
    __set_PRIMASK(interrupt_state);
    return allowed;
}

void Chassis_SetTargetVelocity(int16_t forward_mm_s, int16_t left_mm_s, int16_t yaw_mrad_s)
{
    const ChassisVelocity command = {forward_mm_s, left_mm_s, yaw_mrad_s};
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    if (motion_state != CHASSIS_MOTION_LOCKED)
    {
#if RF4_BOARD_F4C26
        if (!velocity_is_zero(command))
        {
            /* Hand control takes over and requires explicit re-arming of the host. */
            motion_state = CHASSIS_MOTION_HAND_ONLY;
            serial_idle_seen = false;
        }
#endif
        target_velocity = command;
        serial_velocity_active = false;
    }
    __set_PRIMASK(interrupt_state);
}

void Chassis_SetSerialVelocity(int16_t forward_mm_s, int16_t left_mm_s, int16_t yaw_mrad_s,
                               bool from_primary)
{
    const ChassisVelocity command = {forward_mm_s, left_mm_s, yaw_mrad_s};
    const bool stopped = velocity_is_zero(command);
    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    check_serial_timeout(now);

    if (motion_state == CHASSIS_MOTION_HAND_ONLY)
    {
        /* Zero on USART2 confirms the host is idle. Any further nonzero packet invalidates it. */
        if (!stopped)
            serial_idle_seen = false;
        else if (from_primary)
        {
            serial_idle_at = now;
            serial_idle_seen = true;
        }
    }
    else if (motion_state == CHASSIS_MOTION_SERIAL_ALLOWED && !Gamepad_HasDriveControl())
    {
        target_velocity = command;
        serial_velocity_active = !stopped;
        last_serial_command_ms = now;
        serial_timed_out = false;
    }
    __set_PRIMASK(interrupt_state);
}

bool Chassis_SerialTimedOut(void)
{
    return serial_timed_out;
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

    const uint32_t interrupt_state = __get_PRIMASK();
    __disable_irq();
    check_serial_timeout(HAL_GetTick());
    const ChassisVelocity command = target_velocity;
    __set_PRIMASK(interrupt_state);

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

    if (motion_state == CHASSIS_MOTION_LOCKED || velocity_is_zero(command) || CHASSIS_STOP_ASSERTED())
    {
        Motor_StopAll();
        return;
    }

    const float forward = limit_speed(command.forward_mm_s, MAX_FORWARD_MM_S) / 1000.0;
    const float left = limit_speed(command.left_mm_s, MAX_LEFT_MM_S) / 1000.0;
    const float yaw = limit_speed(command.yaw_mrad_s, MAX_YAW_MRAD_S) / 1000.0;

    const int16_t pwm_a = Motor_UpdateSpeedPid(MOTOR_A, forward - left - yaw * YAW_LEVER_ARM_M, wheel_a);
    const int16_t pwm_b = Motor_UpdateSpeedPid(MOTOR_B, forward + left + yaw * YAW_LEVER_ARM_M, wheel_b);
    const int16_t pwm_c = Motor_UpdateSpeedPid(MOTOR_C, forward + left - yaw * YAW_LEVER_ARM_M, wheel_c);
    const int16_t pwm_d = Motor_UpdateSpeedPid(MOTOR_D, forward - left + yaw * YAW_LEVER_ARM_M, wheel_d);

    Motor_SetPwm(MOTOR_A, RF4_BOARD_F4C26 ? -pwm_a : pwm_a);
    Motor_SetPwm(MOTOR_B, pwm_b);
    Motor_SetPwm(MOTOR_C, -pwm_c);
    Motor_SetPwm(MOTOR_D, RF4_BOARD_F4C26 ? pwm_d : -pwm_d);
}
