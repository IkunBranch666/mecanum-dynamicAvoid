/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* USER CODE BEGIN Includes */
#include "timers.h"
#include "battery.h"
#include "chassis.h"
#include "chassis_uart.h"
#include "gamepad.h"
#include "motor.h"
#include "usb_host.h"

#if RF4_BOARD_F4C26
#include "mpu6050.h"
#include "oled.h"
#include "voice_trigger.h"
#include <stdio.h>
#endif
/* USER CODE END Includes */

/* USER CODE BEGIN PD */
enum {
    START_TASK_STACK_WORDS = 256,
    PS2_TASK_STACK_WORDS = 256,
    CONTROL_TASK_STACK_WORDS = 256,
    AUX_TASK_STACK_WORDS = 128,
    OLED_TASK_STACK_WORDS = 256,
    IMU_TASK_STACK_WORDS = 192,
    CONTROL_TASK_PRIORITY = 32,
    START_TASK_PRIORITY = CONTROL_TASK_PRIORITY + 1,
    PS2_TASK_PRIORITY = 24,
    /* Set and clear the voice pins promptly even while the USB task is busy. */
    VOICE_TASK_PRIORITY = PS2_TASK_PRIORITY + 1,
    AUX_TASK_PRIORITY = 8,
    IMU_TASK_PRIORITY = tskIDLE_PRIORITY + 3,
    OLED_TASK_PRIORITY = tskIDLE_PRIORITY + 1
};

#define CONTROL_PERIOD_TICKS pdMS_TO_TICKS(CHASSIS_CONTROL_PERIOD_MS)
/* USER CODE END PD */

/* USER CODE BEGIN Variables */
static TimerHandle_t feedback_timer;
/* USER CODE END Variables */

/* USER CODE BEGIN FunctionPrototypes */
static void ps2Task(void *pvParameters);
static void usartTask(void *pvParameters);
static void robotControlTask(void *pvParameters);
static void statusLedTask(void *pvParameters);
static void batteryTask(void *pvParameters);
static void publishFeedback(TimerHandle_t timer);
#if RF4_BOARD_F4C26
static void imuTask(void *pvParameters);
static void oledTask(void *pvParameters);
#endif
/* USER CODE END FunctionPrototypes */

void startTask(void *pvParameters);
void MX_FREERTOS_Init(void);

void MX_FREERTOS_Init(void)
{
    if (xTaskCreate(startTask, "startTask", START_TASK_STACK_WORDS, NULL, START_TASK_PRIORITY, NULL) != pdPASS)
    {
        Motor_StopAll();
        Error_Handler();
    }
}

/* USER CODE BEGIN Header_startTask */
/* Create the application tasks after HAL initialization in main(). */
/* USER CODE END Header_startTask */
void startTask(void *pvParameters)
{
    /* USER CODE BEGIN startTask */
    (void)pvParameters;
    feedback_timer = xTimerCreate("feedbackTimer", CONTROL_PERIOD_TICKS, pdTRUE, NULL, publishFeedback);

    /* This task outranks all workers, so they start after it deletes itself. */
    if (feedback_timer == NULL
        || xTaskCreate(ps2Task, "ps2Task", PS2_TASK_STACK_WORDS, NULL, PS2_TASK_PRIORITY, NULL) != pdPASS
        || xTaskCreate(statusLedTask, "statusLedTask", AUX_TASK_STACK_WORDS, NULL, AUX_TASK_PRIORITY, NULL) != pdPASS
        || xTaskCreate(batteryTask, "batteryTask", AUX_TASK_STACK_WORDS, NULL, AUX_TASK_PRIORITY, NULL) != pdPASS
        || xTaskCreate(usartTask, "usartTask", AUX_TASK_STACK_WORDS, NULL, AUX_TASK_PRIORITY, NULL) != pdPASS
        || xTaskCreate(robotControlTask, "robotControlTask", CONTROL_TASK_STACK_WORDS, NULL, CONTROL_TASK_PRIORITY, NULL) != pdPASS
        || xTimerStart(feedback_timer, 0) != pdPASS)
    {
        Motor_StopAll();
        Error_Handler();
    }

#if RF4_BOARD_F4C26
    if (xTaskCreate(imuTask, "imuTask", IMU_TASK_STACK_WORDS, NULL, IMU_TASK_PRIORITY, NULL) != pdPASS)
        printf("[IMU] Task creation failed\r\n");
    if (xTaskCreate(VoiceTrigger_Task, "voiceTask", AUX_TASK_STACK_WORDS, NULL, VOICE_TASK_PRIORITY, NULL) != pdPASS)
        printf("[VOICE] Task creation failed\r\n");
    if (xTaskCreate(oledTask, "oledTask", OLED_TASK_STACK_WORDS, NULL, OLED_TASK_PRIORITY, NULL) != pdPASS)
        printf("[OLED] Task creation failed\r\n");
#endif

    vTaskDelete(NULL);
    /* USER CODE END startTask */
}

/* USER CODE BEGIN Application */
static void ps2Task(void *pvParameters)
{
    (void)pvParameters;
    MX_USB_HOST_Init();
    for (;;)
    {
        MX_USB_HOST_Process();
        Gamepad_Process();
        vTaskDelay(1);
    }
}

static void usartTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        ChassisUart_ProcessTextCommand();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void robotControlTask(void *pvParameters)
{
    (void)pvParameters;
    ChassisUart_StartPrimaryReceive();
    TickType_t next_tick = xTaskGetTickCount();
    for (;;)
    {
        if (ChassisUart_TakeEmergencyStopRequest())
            Gamepad_LatchEmergencyStop();
        Chassis_ControlTick();
        next_tick += CONTROL_PERIOD_TICKS;

        TickType_t now = xTaskGetTickCount();
        const TickType_t remaining = next_tick - now;
        if (remaining != 0U && remaining <= portMAX_DELAY / 2U)
        {
            vTaskDelayUntil(&now, remaining);
        }
        else
        {
            /* Rebase the deadline after an overrun, as in the previous task. */
            next_tick = xTaskGetTickCount();
            vTaskDelay(1);
        }
    }
}

static void statusLedTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
#if RF4_BOARD_F4C26
        const TickType_t period = pdMS_TO_TICKS(
            Chassis_GetMotionState() == CHASSIS_MOTION_LOCKED ? 100U : 500U);
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        vTaskDelay(period);
#else
        const TickType_t period = pdMS_TO_TICKS(Gamepad_IsDriveEnabled() ? 2000U : 500U);
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
        vTaskDelay(period);
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
        vTaskDelay(period);
#endif
    }
}

static void batteryTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        Battery_Update();
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
}

static void publishFeedback(TimerHandle_t timer)
{
    (void)timer;
    ChassisUart_PublishFeedback();
}

#if RF4_BOARD_F4C26
static void imuTask(void *pvParameters)
{
    (void)pvParameters;
    for (;;)
    {
        if (Mpu6050_Init())
        {
            TickType_t sample_tick = xTaskGetTickCount();
            while (Mpu6050_Update())
                vTaskDelayUntil(&sample_tick, CONTROL_PERIOD_TICKS);
        }
        /* Retry a missing or disconnected sensor without delaying UART feedback. */
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
}

static void oledTask(void *pvParameters)
{
    (void)pvParameters;
    bool display_ready = false;

    for (;;)
    {
        if (display_ready)
            display_ready = Oled_IsConnected();
        else
            display_ready = Oled_ShowStartupScreen();

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif
/* USER CODE END Application */
