#include "main.h"
#include "permit.h"

#define TTL_MS 240U
#define MIN_STEP_MS 40U
#define MAX_STEP_MS 160U
#define REQUIRED_SCANS 3U
#define TOKEN_MASK 0xfffffUL
#define HISTORY 16U
#define VALID_BIT 0x8000U
#define DIRECTION_BITS 0x03ffU

typedef struct {
    uint32_t id;
    uint32_t issued_ms;
    bool usable;
} Challenge;

typedef struct {
    uint32_t token;
    uint32_t last_ms;
    uint32_t wait_since;
    uint16_t seq;
    uint16_t directions;
    uint16_t following;
    uint8_t streak;
    bool wait;
    bool denied;
} Gate;

static volatile Gate gate = {.wait = true};
static volatile Challenge ring[HISTORY];

static uint32_t enter(void)
{
    uint32_t previous = __get_PRIMASK();
    __disable_irq();
    return previous;
}

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

uint16_t Permit_Crc16(const uint8_t *p, unsigned int size)
{
    uint16_t crc = 0xffffU;
    while (size-- != 0U) {
        crc ^= (uint16_t)(*p++ << 8);
        for (unsigned int i = 0; i < 8U; ++i)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    return crc;
}

/* All helpers ending in _locked run with IRQs masked. Keep CRC outside. */
static void wait_locked(uint32_t now, bool obstacle)
{
    gate.wait = true;
    gate.wait_since = now;
    gate.denied = obstacle;
    gate.following = 0;
}

static void reset_locked(uint32_t now)
{
    gate.streak = 0;
    gate.directions = 0;
    wait_locked(now, false);
    for (unsigned int i = 0; i < HISTORY; ++i)
        ring[i].usable = false;
}

void Permit_Revoke(void)
{
    const uint32_t irq = enter();
    reset_locked(HAL_GetTick());
    __set_PRIMASK(irq);
}

static bool ready_locked(uint32_t now)
{
    if (gate.streak && now - gate.last_ms >= TTL_MS)
        reset_locked(now);
    return gate.streak >= REQUIRED_SCANS;
}

bool Permit_Ready(void)
{
    const uint32_t irq = enter();
    const bool ready = ready_locked(HAL_GetTick());
    __set_PRIMASK(irq);
    return ready;
}

/* A local release gesture is followed by a separate neutral HID report. */
bool Permit_BeginHand(void)
{
    const uint32_t irq = enter();
    const uint32_t now = HAL_GetTick();
    const bool ready = ready_locked(now);
    if (ready)
        wait_locked(now, false);
    __set_PRIMASK(irq);
    return ready;
}

/* Diagnostic pad input is never a velocity target or an arming condition.
 * Twin receivers emit neutral reports on the unused channel as well. */
typedef struct {
    uint32_t tick;
    uint8_t code;
    bool seen;
} PadSample;
static volatile PadSample pads[2];

static uint16_t direction(ChassisVelocity v);

void Permit_ClearPad(void)
{
    const uint32_t irq = enter();
    pads[0].seen = pads[1].seen = false;
    __set_PRIMASK(irq);
}

void Permit_ReportPad(uint8_t channel, ChassisVelocity request, uint32_t report_ms)
{
    if (channel < 1U || channel > 2U)
        return;
    uint16_t bit = direction(request);
    uint8_t code = 0xfeU; /* neutral */
    if (bit) {
        code = 0;
        while ((bit >>= 1) != 0U)
            ++code;
    }
    const uint32_t irq = enter();
    pads[channel - 1U] = (PadSample){report_ms, code, true};
    __set_PRIMASK(irq);
}

static void pad_snapshot_locked(uint32_t now, uint8_t *out)
{
    out[0] = 0xffU; /* missing */
    out[1] = 0;
    for (unsigned int i = 0; i < 2U; ++i) {
        if (!pads[i].seen || now - pads[i].tick >= PAD_RX_TIMEOUT_MS) {
            pads[i].seen = false;
            continue;
        }
        if (out[0] < 10U) {
            if (pads[i].code == 0xfeU)
                continue;
            out[0] = 0xfdU; /* two active inputs, no unambiguous direction */
            out[1] = 0;
            return;
        }
        out[0] = pads[i].code;
        out[1] = (uint8_t)(i+1U);
    }
}

void Permit_Issue(uint8_t feedback[3], uint8_t trailer[PAD_TRAILER_SIZE])
{
    const uint32_t irq = enter();
    const uint32_t now = HAL_GetTick();
    const bool ready = ready_locked(now);
    const uint32_t id = (gate.token + 1U) & TOKEN_MASK;
    gate.token = id;
    ring[id % HISTORY] = (Challenge){id, now, true};
    feedback[0] = (uint8_t)((id >> 16) | (ready ? PERMIT_READY : 0U)
        | (gate.wait ? PERMIT_NEUTRAL_REQUIRED : 0U)
        | (gate.denied ? PERMIT_DENIED : 0U) | (gate.following ? PERMIT_FOLLOW : 0U));
    feedback[1] = (uint8_t)(id >> 8);
    feedback[2] = (uint8_t)id;
    /* HA v2 is deliberately incompatible with NP v1 (no motor PWM). */
    trailer[0] = 'H';
    trailer[1] = 'A';
    trailer[2] = PAD_TRAILER_SIZE;
    trailer[3] = PERMIT_VERSION;
    pad_snapshot_locked(now, trailer + 4);
    const uint16_t mask = ready ? gate.directions : 0U;
    trailer[6] = (uint8_t)(mask >> 8);
    trailer[7] = (uint8_t)mask;
    trailer[8] = (uint8_t)(gate.seq >> 8);
    trailer[9] = (uint8_t)gate.seq;
    __set_PRIMASK(irq);
}

void Permit_Receive(const uint8_t f[PERMIT_SIZE])
{
    /* Called by the primary UART parser after sync, length and sum8 checks. */
    const uint32_t id = ((uint32_t)f[5] << 16) | be16(f + 6);
    const uint16_t seq = be16(f + 8);
    const uint16_t bits = be16(f + 10);
    if (f[4] != PERMIT_VERSION || id > TOKEN_MASK || (bits & ~DIRECTION_BITS) != VALID_BIT
        || Permit_Crc16(f, 12U) != be16(f + 12)) {
        Permit_Revoke();
        return;
    }
    const uint32_t irq = enter();
    const uint32_t now = HAL_GetTick();
    (void)ready_locked(now);
    const Challenge c = ring[id % HISTORY];
    const uint32_t delta = c.issued_ms - gate.last_ms;
    const uint16_t advance = (uint16_t)(seq - gate.seq);
    if (!c.usable || c.id != id || now - c.issued_ms >= TTL_MS
        || (gate.streak && (delta < MIN_STEP_MS || delta > MAX_STEP_MS
            || advance == 0U || advance >= 0x8000U))) {
        reset_locked(now);
        __set_PRIMASK(irq);
        return;
    }
    /* Consume this challenge and all older ones. A retry cannot extend TTL. */
    for (unsigned int i = 0; i < HISTORY; ++i)
        if (ring[i].usable && now - ring[i].issued_ms >= now - c.issued_ms)
            ring[i].usable = false;
    if (gate.streak && advance != 1U) {
        gate.streak = 0;
        wait_locked(now, false);
    }
    gate.seq = seq;
    gate.last_ms = c.issued_ms;
    gate.directions = bits & DIRECTION_BITS;
    if (gate.streak < REQUIRED_SCANS && ++gate.streak == REQUIRED_SCANS)
        wait_locked(now, false);
    if (gate.following && !(gate.following & gate.directions))
        wait_locked(now, true);
    __set_PRIMASK(irq);
}

void Permit_OnNeutral(uint32_t report_ms)
{
    const uint32_t irq = enter();
    const uint32_t now = HAL_GetTick();
    /* A queued or same-millisecond report cannot clear a later inhibition. */
    if (ready_locked(now) && gate.wait && now - report_ms < now - gate.wait_since
        && Chassis_GetMotionState() == CHASSIS_MOTION_HAND_ONLY) {
        gate.wait = false;
        gate.denied = false;
        gate.following = 0;
    }
    __set_PRIMASK(irq);
}

static uint16_t direction(ChassisVelocity v)
{
    const int x = v.forward_mm_s, y = v.left_mm_s;
    if (!x && !y)
        return v.yaw_mrad_s ? (1U << 8) : 0U;
    if (v.yaw_mrad_s || (x && y && x != y && x != -y))
        return 1U << 9;
    if (!x) return y < 0 ? 1U << 2 : 1U << 6;
    if (!y) return x > 0 ? 1U << 0 : 1U << 4;
    if (x > 0) return y < 0 ? 1U << 1 : 1U << 7;
    return y < 0 ? 1U << 3 : 1U << 5;
}

bool Permit_Allow(ChassisVelocity request)
{
    const uint16_t bit = direction(request);
    const uint32_t irq = enter();
    const uint32_t now = HAL_GetTick();
    gate.following = 0;
    if (ready_locked(now) && !gate.wait && bit
        && Chassis_GetMotionState() == CHASSIS_MOTION_HAND_ONLY) {
        if ((gate.directions & bit) == 0U)
            wait_locked(now, true);
        else
            gate.following = bit;
    }
    const bool pass = gate.following != 0U;
    __set_PRIMASK(irq);
    return pass;
}
