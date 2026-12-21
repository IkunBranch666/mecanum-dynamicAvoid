#ifndef C26_PERMIT_H
#define C26_PERMIT_H
#include "chassis.h"

#if !defined(C26_HAND_ASSIST) || C26_HAND_ASSIST != 1
#error Select the dedicated C26_hand_assist_100 target.
#endif
#define PERMIT_TYPE 0x53U
#define PERMIT_VERSION 2U
#define PERMIT_SIZE 15U
#define PERMIT_CAPABLE 0x20U
#define PERMIT_READY 0x80U
#define PERMIT_NEUTRAL_REQUIRED 0x40U
#define PERMIT_DENIED 0x20U
#define PERMIT_FOLLOW 0x10U

/* A direction permission can veto an existing gamepad request, never create one. */
#define PAD_TRAILER_SIZE 12U
#define PAD_RX_TIMEOUT_MS 200U
void Permit_ReportPad(uint8_t channel, ChassisVelocity request, uint32_t report_ms);
void Permit_ClearPad(void);
void Permit_Issue(uint8_t feedback[3], uint8_t trailer[PAD_TRAILER_SIZE]);
uint16_t Permit_Crc16(const uint8_t *p, unsigned int size);
void Permit_Receive(const uint8_t frame[PERMIT_SIZE]);
void Permit_Revoke(void);
void Permit_OnNeutral(uint32_t report_ms);
bool Permit_Ready(void);
bool Permit_BeginHand(void);
bool Permit_Allow(ChassisVelocity request);
#endif
