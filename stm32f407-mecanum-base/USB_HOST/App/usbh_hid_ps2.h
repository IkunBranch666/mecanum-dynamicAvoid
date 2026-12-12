
#ifndef __USBH_HID_PS2_H
#define __USBH_HID_PS2_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbh_hid.h"

#define BeiTong_Asura_2				1

#define HID_CUSTOM_DEVICE_TYPE		BeiTong_Asura_2

#if (HID_CUSTOM_DEVICE_TYPE == BeiTong_Asura_2)
	#define HID_CUSTOM_BUFFER_SIZE		64
#else
	#define HID_CUSTOM_BUFFER_SIZE		0
#endif

#if (HID_CUSTOM_BUFFER_SIZE == 0)
	#error "Please select a HID_CUSTOM_DEVICE_TYPE"
#endif

#define KEYCODE_X			0x01
#define KEYCODE_A			0x02
#define KEYCODE_B			0x04
#define KEYCODE_Y			0x08
#define KEYCODE_LB			0x10
#define KEYCODE_RB			0x20
#define KEYCODE_LT			0x40
#define KEYCODE_RT			0x80

#define KEYCODE_BACK		0x01
#define KEYCODE_START		0x02
#define KEYCODE_AXIS1_M		0x04
#define KEYCODE_AXIS2_M		0x08
#define KEYCODE_LOGO		0x10

#define KEYCODE_AXIS0_Dft	0x0F
#define KEYCODE_AXIS0_UP	0x00
#define KEYCODE_AXIS0_RIGHT	0x02
#define KEYCODE_AXIS0_DOWN	0x04
#define KEYCODE_AXIS0_LEFT	0x06




typedef struct _HID_Joystick_Info
{
	uint8_t Button_Key; //normal:0; LT:0x40; RT:0x80; LB:0x10; RB:0x20; X:0x01; A:0x02; B:0x04; Y:0x08;
	uint8_t Button_Ctrl;
	uint8_t Button_Axis0;
	uint8_t Axis1_X;
	uint8_t Axis1_Y;
	uint8_t Axis2_X;
	uint8_t Axis2_Y;
}
HID_Joystick_Info_TypeDef;

USBH_StatusTypeDef USBH_HID_CustomInit(USBH_HandleTypeDef *phost);
HID_Joystick_Info_TypeDef *USBH_HID_GetJoystickInfo(USBH_HandleTypeDef *phost);
uint8_t* USBH_HID_GetJoystickRawData(USBH_HandleTypeDef *phost);

#ifdef __cplusplus
}
#endif

#endif 
