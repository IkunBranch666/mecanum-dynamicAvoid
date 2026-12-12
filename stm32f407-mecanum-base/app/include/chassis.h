#ifndef MECANUM_BASE_CHASSIS_H
#define MECANUM_BASE_CHASSIS_H

#include <stdbool.h>
#include <stdint.h>

#define CHASSIS_CONTROL_PERIOD_MS 20U
#define CHASSIS_SERIAL_TIMEOUT_MS 300U

typedef struct {
    int16_t forward_mm_s;
    int16_t left_mm_s;
    int16_t yaw_mrad_s;
} ChassisVelocity;

typedef enum {
    CHASSIS_MOTION_LOCKED,
    CHASSIS_MOTION_HAND_ONLY,
    CHASSIS_MOTION_SERIAL_ALLOWED
} ChassisMotionState;

ChassisMotionState Chassis_GetMotionState(void);
void Chassis_LatchEmergencyStop(void);
void Chassis_ReleaseEmergencyStop(void);
bool Chassis_AllowSerialControl(void);

void Chassis_SetTargetVelocity(int16_t forward_mm_s, int16_t left_mm_s, int16_t yaw_mrad_s);
void Chassis_SetSerialVelocity(int16_t forward_mm_s, int16_t left_mm_s, int16_t yaw_mrad_s,
                               bool from_primary);
bool Chassis_SerialTimedOut(void);
void Chassis_ControlTick(void);
ChassisVelocity Chassis_GetMeasuredVelocity(void);

#endif
