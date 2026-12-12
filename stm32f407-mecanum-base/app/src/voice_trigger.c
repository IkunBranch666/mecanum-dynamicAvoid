#include "voice_trigger.h"
#include "main.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>

#define VOICE_PULSE_MS 1000U

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
} VoicePin;

static const VoicePin voice_pins[VOICE_TRIGGER_COUNT] = {
    [VOICE_TRIGGER_X] = {VOICE_X_GPIO_Port, VOICE_X_Pin},
    [VOICE_TRIGGER_A] = {VOICE_A_GPIO_Port, VOICE_A_Pin},
    [VOICE_TRIGGER_B] = {VOICE_B_GPIO_Port, VOICE_B_Pin}
};

static TaskHandle_t voice_task;
static volatile bool pulse_busy;

void VoiceTrigger_Request(VoiceTrigger trigger)
{
    if (voice_task == NULL || (unsigned int)trigger >= VOICE_TRIGGER_COUNT)
        return;

    taskENTER_CRITICAL();
    const bool accepted = !pulse_busy;
    if (accepted)
        pulse_busy = true;
    taskEXIT_CRITICAL();

    /* Reserve the single voice module through the pulse, with no queued replay. */
    if (accepted)
        (void)xTaskNotify(voice_task, (uint32_t)trigger, eSetValueWithOverwrite);
}

void VoiceTrigger_Task(void *argument)
{
    (void)argument;
    voice_task = xTaskGetCurrentTaskHandle();
    for (;;)
    {
        uint32_t channel;
        if (xTaskNotifyWait(0, UINT32_MAX, &channel, portMAX_DELAY) == pdTRUE)
        {
            const VoicePin *output = &voice_pins[channel];
            HAL_GPIO_WritePin(output->port, output->pin, GPIO_PIN_SET);
            vTaskDelay(pdMS_TO_TICKS(VOICE_PULSE_MS));
            HAL_GPIO_WritePin(output->port, output->pin, GPIO_PIN_RESET);
            pulse_busy = false;
        }
    }
}
