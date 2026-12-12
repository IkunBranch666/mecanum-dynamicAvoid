#ifndef MECANUM_BASE_GAMEPAD_H
#define MECANUM_BASE_GAMEPAD_H

#include <stdbool.h>
#include <stdint.h>

void Gamepad_ReceiveReport(const uint8_t *report, uint16_t length, uint16_t vendor_id, uint16_t product_id);
void Gamepad_Disconnect(void);
void Gamepad_LatchEmergencyStop(void);
void Gamepad_ToggleDriveMode(void);
void Gamepad_CheckTimeout(void);
bool Gamepad_IsDriveEnabled(void);
bool Gamepad_HasDriveControl(void);
void Gamepad_Process(void);

#endif
