
#include "usbh_hid_ps2.h"

#include <string.h>

static USBH_StatusTypeDef USBH_HID_CustomDecode(USBH_HandleTypeDef *phost);

uint8_t					  joystick_info[64];
uint8_t                   report_data[64];
uint8_t                   rx_report_buf[64];

/**
  * @brief  USBH_HID_CustomInit
  *         The function init the HID mouse.
  * @param  phost: Host handle
  * @retval USBH Status
  */
/* 【新增】自定义手柄初始化：
   清零收发缓冲，限定上报长度上限，把 pData 指向接收缓冲，并初始化 HID FIFO。 */
USBH_StatusTypeDef USBH_HID_CustomInit(USBH_HandleTypeDef *phost)
{
  HID_HandleTypeDef *HID_Handle = (HID_HandleTypeDef *) phost->pActiveClass->pData;


  memset(report_data, 0x00, sizeof(report_data));
  memset(rx_report_buf, 0x00, sizeof(rx_report_buf));

  if (HID_Handle->length > sizeof(report_data))
  {
    HID_Handle->length = sizeof(report_data);
  }
  HID_Handle->pData = (uint8_t *)(void *)rx_report_buf;
  USBH_HID_FifoInit(&HID_Handle->fifo, phost->device.Data, HID_QUEUE_SIZE * sizeof(report_data));

  return USBH_OK;
}

/**
  * @brief  USBH_HID_GetDeviceInfo
  *         The function return device information.
  * @param  phost: Host handle
  * @retval mouse information
  */
uint8_t* USBH_HID_GetJoystickRawData(USBH_HandleTypeDef *phost)
{
  if (USBH_HID_CustomDecode(phost) == USBH_OK)
  {
    return joystick_info;
  }
  else
  {
    return NULL;
  }
}

/**
  * @brief  USBH_HID_CustomDecode
  *         The function decode device data.
  * @param  phost: Host handle
  * @retval USBH Status
  */
static USBH_StatusTypeDef USBH_HID_CustomDecode(USBH_HandleTypeDef *phost)
{
  HID_HandleTypeDef *HID_Handle = (HID_HandleTypeDef *) phost->pActiveClass->pData;

  if (HID_Handle->length == 0U)
  {
    return USBH_FAIL;
  }
  /*Fill report */
  if (USBH_HID_FifoRead(&HID_Handle->fifo, &report_data, HID_Handle->length) ==  HID_Handle->length)
  {
    /*Decode report */
	  memcpy(joystick_info, report_data, HID_Handle->length);

    return USBH_OK;
  }
  return   USBH_FAIL;
}
