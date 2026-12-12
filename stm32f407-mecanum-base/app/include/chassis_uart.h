#ifndef MECANUM_BASE_CHASSIS_UART_H
#define MECANUM_BASE_CHASSIS_UART_H

#include <stdbool.h>

#include <stdint.h>

void ChassisUart_StartPrimaryReceive(void);
bool ChassisUart_TakeEmergencyStopRequest(void);
void ChassisUart_StartAuxiliaryReceive(void);
void ChassisUart_ProcessTextCommand(void);
void ChassisUart_PublishFeedback(void);

#endif
