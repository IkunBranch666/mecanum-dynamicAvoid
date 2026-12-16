#include "permit.h"
#include "gamepad.h"
#include "chassis.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#if RF4_BOARD_F4C26
#include "voice_trigger.h"
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DPAD_SPEED_MM_S 350
#define GAMEPAD_INPUT_TIMEOUT_MS PAD_RX_TIMEOUT_MS
#define GAMEPAD_REPORT_SIZE 7U
#define CONTROL_BUTTON_START 0x20U
#define HAT_MASK 0x0FU
#define HAT_CENTERED 0x0FU

typedef struct {
    signed char forward;
    signed char left;
} DpadDirection;

/* HID hat values start at up and advance clockwise. */
static const DpadDirection dpad_directions[] = {
    { 1,  0}, { 1, -1}, { 0, -1}, {-1, -1},
    {-1,  0}, {-1,  1}, { 0,  1}, { 1,  1}
};

static volatile bool drive_enabled = true;
static volatile uint8_t drive_report_id;
#if !RF4_BOARD_F4C26
static uint32_t drive_tick;
#endif
static uint8_t centered_reports;
static uint8_t logged_reports;
static uint8_t logged_unknown_report;
static uint8_t last_start_buttons;
static uint8_t pending_report[GAMEPAD_REPORT_SIZE];
static uint32_t pending_tick;
static bool pending_valid;
static bool pending_legacy_layout;

#if RF4_BOARD_F4C26
#define FACE_BUTTON_X 0x80U
#define FACE_BUTTON_A 0x40U
#define FACE_BUTTON_B 0x20U
#define FACE_BUTTON_Y 0x10U
#define CONTROL_BUTTON_SELECT 0x10U
#define ARM_BUTTONS (CONTROL_BUTTON_SELECT | CONTROL_BUTTON_START)
#define ARM_HOLD_MS 1000U

typedef enum {
    ARM_NO_CHANGE,
    ARM_HAND_CONTROL,
    ARM_SERIAL_CONTROL,
    ARM_SERIAL_NEEDS_IDLE
} ArmResult;

typedef struct {
    uint8_t released_channels;
    uint8_t channel;
    uint32_t started_at;
    uint32_t updated_at;
    bool held_long_enough;
} ArmGesture;

static uint8_t last_voice_buttons[2];
static uint8_t voice_reports_seen;
static uint8_t emergency_buttons_down;
static uint8_t supervised_channel;
static uint32_t last_supervised_report;
static ArmGesture arm_gesture;

static bool legacy_hat_is_valid(uint8_t buttons)
{
    const uint8_t hat = buttons & HAT_MASK;
    return hat < sizeof(dpad_directions) / sizeof(dpad_directions[0]) || hat == HAT_CENTERED;
}

/* Called with the scheduler protected. The motor task owns the PWM outputs. */
static void latch_emergency_stop(void)
{
    Chassis_LatchEmergencyStop();
    Permit_ClearPad();
    drive_report_id = 0U;
    centered_reports = 0U;
    supervised_channel = 0U;
    arm_gesture = (ArmGesture){0};
}

static void check_supervisor_timeout(uint32_t now)
{
    if (supervised_channel != 0U && now - last_supervised_report >= GAMEPAD_INPUT_TIMEOUT_MS)
        latch_emergency_stop();
}

static void cancel_arm_gesture(void)
{
    arm_gesture.released_channels &= (uint8_t)~(1U << (arm_gesture.channel - 1U));
    arm_gesture.channel = 0U;
    arm_gesture.held_long_enough = false;
}

/* A gesture must start after neutral and end with both buttons released. */
static bool arm_gesture_completed(uint8_t channel, uint8_t mask, uint8_t required, bool centered)
{
    const uint8_t controls = pending_report[6];
    const uint8_t buttons = controls & ARM_BUTTONS;
    if (arm_gesture.channel != 0U && pending_tick - arm_gesture.updated_at >= GAMEPAD_INPUT_TIMEOUT_MS)
        cancel_arm_gesture();
    if (!centered || (controls & (uint8_t)~ARM_BUTTONS) != 0U)
    {
        arm_gesture.released_channels &= (uint8_t)~mask;
        if (arm_gesture.channel == channel)
            cancel_arm_gesture();
        return false;
    }
    if (arm_gesture.channel != 0U && arm_gesture.channel != channel)
        return false;
    if (buttons == 0U)
    {
        const bool completed = arm_gesture.channel == channel && arm_gesture.held_long_enough;
        arm_gesture.channel = 0U;
        arm_gesture.held_long_enough = false;
        arm_gesture.released_channels |= mask;
        return completed;
    }

    if (buttons == required && (arm_gesture.released_channels & mask) != 0U)
    {
        if (arm_gesture.channel == 0U)
        {
            arm_gesture.channel = channel;
            arm_gesture.started_at = pending_tick;
        }
        arm_gesture.updated_at = pending_tick;
        if (pending_tick - arm_gesture.started_at >= ARM_HOLD_MS)
            arm_gesture.held_long_enough = true;
    }
    else if (arm_gesture.channel == channel)
    {
        /* Allow the two reset buttons to be released in either order. */
        if (arm_gesture.held_long_enough && (buttons & required) == buttons)
            arm_gesture.updated_at = pending_tick;
        else
            cancel_arm_gesture();
    }
    return false;
}
#endif

static void stop_drive(void)
{
    if (drive_report_id != 0U)
    {
        Chassis_SetTargetVelocity(0, 0, 0);
        drive_report_id = 0U;
    }
}

void Gamepad_CheckTimeout(void)
{
    taskENTER_CRITICAL();
#if RF4_BOARD_F4C26
    check_supervisor_timeout(HAL_GetTick());
#else
    if (drive_report_id != 0U && HAL_GetTick() - drive_tick >= GAMEPAD_INPUT_TIMEOUT_MS)
    {
        stop_drive();
        centered_reports = 0U;
    }
#endif
    taskEXIT_CRITICAL();
}

bool Gamepad_HasDriveControl(void)
{
    return drive_report_id != 0U;
}

bool Gamepad_IsDriveEnabled(void)
{
    return drive_enabled;
}

void Gamepad_LatchEmergencyStop(void)
{
    taskENTER_CRITICAL();
#if RF4_BOARD_F4C26
    latch_emergency_stop();
#else
    Chassis_LatchEmergencyStop();
    drive_report_id = 0U;
    centered_reports = 0U;
#endif
    pending_valid = false;
    taskEXIT_CRITICAL();
}

void Gamepad_Disconnect(void)
{
    taskENTER_CRITICAL();
#if RF4_BOARD_F4C26
    latch_emergency_stop();
    emergency_buttons_down = 0U;
#else
    stop_drive();
#endif
    centered_reports = 0U;
    pending_valid = false;
    logged_reports = 0U;
    logged_unknown_report = 0U;
    last_start_buttons = 0U;
#if RF4_BOARD_F4C26
    voice_reports_seen = 0U;
#endif
    taskEXIT_CRITICAL();
}

void Gamepad_ToggleDriveMode(void)
{
    taskENTER_CRITICAL();
    drive_enabled = !drive_enabled;
    centered_reports = 0U;
    stop_drive();
    taskEXIT_CRITICAL();
    printf("\r\n[PS2] Drive %s\r\n", drive_enabled ? "on" : "off");
}

void Gamepad_ReceiveReport(const uint8_t *report, uint16_t length, uint16_t vendor_id, uint16_t product_id)
{
    uint32_t received_at = HAL_GetTick();
    uint8_t channel, mask;
    if (length == 0U)
        return;
    if (length < GAMEPAD_REPORT_SIZE || report[0] < 1U || report[0] > 2U)
    {
        if (!logged_unknown_report)
        {
            logged_unknown_report = 1U;
            printf("\r\n[PS2] Unrecognized HID input id=%u bytes=%u\r\n",
                   (unsigned int)report[0], (unsigned int)length);
        }
        return;
    }

    channel = report[0];
    mask = (uint8_t)(1U << (channel - 1U));
    /* The extended 0810:0001 reports store button fields after the axes. */
    const bool legacy_layout = !(vendor_id == 0x0810U && product_id == 0x0001U && length >= 9U);
#if RF4_BOARD_F4C26
    if (legacy_layout)
    {
        taskENTER_CRITICAL();
        check_supervisor_timeout(received_at);
        if ((report[5] & FACE_BUTTON_Y) != 0U)
        {
            emergency_buttons_down |= mask;
            latch_emergency_stop();
        }
        else
        {
            emergency_buttons_down &= (uint8_t)~mask;
            if (channel == supervised_channel && legacy_hat_is_valid(report[5]))
                last_supervised_report = received_at;
        }
        taskEXIT_CRITICAL();
    }
#endif
    if ((logged_reports & mask) == 0U)
    {
        logged_reports |= mask;
        printf("\r\n[PS2] HID input id=%u bytes=%u data=%02X %02X %02X %02X %02X %02X %02X\r\n",
               (unsigned int)channel, (unsigned int)length,
               (unsigned int)report[0], (unsigned int)report[1],
               (unsigned int)report[2], (unsigned int)report[3],
               (unsigned int)report[4], (unsigned int)report[5],
               (unsigned int)report[6]);
    }

    memcpy(pending_report, report, sizeof(pending_report));
    pending_legacy_layout = legacy_layout;
    pending_tick = received_at;
    pending_valid = true;
}

static int stick_offset(uint8_t value)
{
    int offset = 128 - value;
    return abs(offset) > 20 ? offset : 0;
}

static void process_start_button(uint8_t mask)
{
    const bool pressed = (pending_report[6] & CONTROL_BUTTON_START) != 0U;
    const bool was_pressed = (last_start_buttons & mask) != 0U;

    if (pressed)
        last_start_buttons |= mask;
    else
        last_start_buttons &= (uint8_t)~mask;

#if RF4_BOARD_F4C26
    const bool select_pressed = (pending_report[6] & CONTROL_BUTTON_SELECT) != 0U;
#else
    const bool select_pressed = false;
#endif
    if (pressed && !was_pressed && !select_pressed)
        Gamepad_ToggleDriveMode();
}

#if RF4_BOARD_F4C26
static ArmResult process_motion_gesture(uint8_t channel, uint8_t mask, bool centered)
{
    const ChassisMotionState motion_state = Chassis_GetMotionState();
    if (emergency_buttons_down != 0U || motion_state == CHASSIS_MOTION_SERIAL_ALLOWED)
        return ARM_NO_CHANGE;

    const bool locked = motion_state == CHASSIS_MOTION_LOCKED;
    if (!locked && channel != supervised_channel)
        return ARM_NO_CHANGE;
    const uint8_t buttons = locked ? ARM_BUTTONS : CONTROL_BUTTON_SELECT;
    if (!arm_gesture_completed(channel, mask, buttons, centered))
        return ARM_NO_CHANGE;

    arm_gesture = (ArmGesture){0};
    if (locked)
    {
        /* Physical bench firmware stays latched, even on the arm gesture.
         * Only native test builds exercise the hand-only control path. */
#if !defined(C26_HOST_STUB) || defined(__arm__) || defined(__CC_ARM)
        return ARM_NO_CHANGE;
#else
        Permit_ClearPad();
        supervised_channel = channel;
        last_supervised_report = pending_tick;
        drive_enabled = true;
        Chassis_ReleaseEmergencyStop();
        return ARM_HAND_CONTROL;
#endif
    }
    return Chassis_AllowSerialControl() ? ARM_SERIAL_CONTROL : ARM_SERIAL_NEEDS_IDLE;
}

static void process_voice_buttons(uint8_t channel, uint8_t mask, bool allowed)
{
    /* In this report layout, X is left, A is down, and B is right. */
    const uint8_t keys = pending_report[5] & (FACE_BUTTON_X | FACE_BUTTON_A | FACE_BUTTON_B);
    const uint8_t index = channel - 1U;
    const uint8_t pressed = keys & (uint8_t)~last_voice_buttons[index];
    const bool had_previous_report = (voice_reports_seen & mask) != 0U;
    last_voice_buttons[index] = keys;
    voice_reports_seen |= mask;

    /* The first report seeds the edge detector, including buttons held at reconnect. */
    if (!allowed || !had_previous_report)
        return;

    if ((pressed & FACE_BUTTON_X) != 0U)
        VoiceTrigger_Request(VOICE_TRIGGER_X);
    else if ((pressed & FACE_BUTTON_A) != 0U)
        VoiceTrigger_Request(VOICE_TRIGGER_A);
    else if ((pressed & FACE_BUTTON_B) != 0U)
        VoiceTrigger_Request(VOICE_TRIGGER_B);
}
#endif

void Gamepad_Process(void)
{
    uint8_t channel, mask, hat;
    int vx, vy, wz;
    bool handle_buttons = false;
#if RF4_BOARD_F4C26
    ArmResult arm_result = ARM_NO_CHANGE;
#endif

    if (!pending_valid)
        return;
    pending_valid = false;

    channel = pending_report[0];
    mask = (uint8_t)(1U << (channel - 1U));
    /* The F4C26 report puts left X/Y at bytes 3/4 and right X at byte 1. */
    vx = stick_offset(pending_report[4]) * 2;
    vy = stick_offset(pending_report[3]) * 2;
    wz = stick_offset(pending_report[1]) * 10;

    hat = pending_report[pending_legacy_layout ? 5U : 6U] & HAT_MASK;
    if (hat < sizeof(dpad_directions) / sizeof(dpad_directions[0]))
    {
        vx = dpad_directions[hat].forward * DPAD_SPEED_MM_S;
        vy = dpad_directions[hat].left * DPAD_SPEED_MM_S;
        wz = 0;
    }
    const bool moving = vx != 0 || vy != 0 || wz != 0;

    taskENTER_CRITICAL();
    const bool fresh = HAL_GetTick() - pending_tick < GAMEPAD_INPUT_TIMEOUT_MS;
#if RF4_BOARD_F4C26
    const bool valid_legacy = pending_legacy_layout && legacy_hat_is_valid(pending_report[5]);
    if (fresh && valid_legacy)
    {
        const bool centered = !moving && stick_offset(pending_report[2]) == 0
            && pending_report[5] == HAT_CENTERED;
        arm_result = process_motion_gesture(channel, mask, centered);
        if (emergency_buttons_down == 0U && (supervised_channel == 0U || supervised_channel == channel)) {
            const ChassisVelocity request = {(int16_t)vx, (int16_t)vy, (int16_t)wz};
            Permit_ReportPad(channel, request, pending_tick);
        }
    }
    const bool control_allowed = valid_legacy && supervised_channel == channel;
#else
    const bool control_allowed = true;
#endif
    if (fresh && control_allowed && (drive_report_id == 0U || drive_report_id == channel))
    {
        handle_buttons = pending_legacy_layout && (centered_reports & mask) != 0U;
        if (!moving)
        {
            centered_reports |= mask;
            if (drive_report_id == channel)
                stop_drive();
#if RF4_BOARD_F4C26
            /* Only a recent, supervised neutral HID report may re-arm the veto. */
            if (drive_enabled && pending_report[5] == HAT_CENTERED
                && pending_report[6] == 0U && stick_offset(pending_report[2]) == 0)
                Permit_OnNeutral(pending_tick);
#endif
        }
        else if (drive_enabled && (centered_reports & mask) != 0U)
        {
            Chassis_SetTargetVelocity((int16_t)vx, (int16_t)vy, (int16_t)wz);
#if !RF4_BOARD_F4C26
            drive_tick = pending_tick;
#endif
            drive_report_id = channel;
        }
    }
    taskEXIT_CRITICAL();

    if (handle_buttons)
        process_start_button(mask);
#if RF4_BOARD_F4C26
    if (fresh && valid_legacy)
        process_voice_buttons(channel, mask, handle_buttons);
    if (arm_result == ARM_HAND_CONTROL)
        printf("\r\n[STOP] Released for hand control\r\n");
    else if (arm_result == ARM_SERIAL_CONTROL)
        printf("\r\n[STOP] Serial armed\r\n");
    else if (arm_result == ARM_SERIAL_NEEDS_IDLE)
        printf("\r\n[STOP] Serial motion disabled in permit lab\r\n");
#endif
}
