#include "battery.h"
#include "adc.h"
#include "stm32f4xx_ll_adc.h"
#include "FreeRTOS.h"
#include "task.h"

enum {
    ADC_COUNTS = 4095U,
    ADC_TIMEOUT_MS = 5U,
    SAMPLE_COUNT = 5U,
    BATTERY_DIVIDER = 4U, /* PC2 receives VIN through a nominal 30 kOhm / 10 kOhm divider. */
    BATTERY_EMPTY_MV = 8400U,
    BATTERY_FULL_MV = 12600U
};

static BatterySample latest_battery;

static bool read_adc(uint32_t channel, uint16_t *sample)
{
    ADC_ChannelConfTypeDef config = {0};
    config.Channel = channel;
    config.Rank = 1U;
    config.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &config) != HAL_OK)
        return false;

    if (channel == ADC_CHANNEL_VREFINT)
        vTaskDelay(pdMS_TO_TICKS(2U));

    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
        (void)HAL_ADC_Stop(&hadc1);
        return false;
    }

    const bool ready = HAL_ADC_PollForConversion(&hadc1, ADC_TIMEOUT_MS) == HAL_OK;
    const uint32_t result = ready ? HAL_ADC_GetValue(&hadc1) : 0U;
    if (HAL_ADC_Stop(&hadc1) != HAL_OK || !ready || result > ADC_COUNTS)
        return false;
    *sample = (uint16_t)result;
    return true;
}

static uint8_t battery_percent(uint32_t voltage)
{
    if (voltage <= BATTERY_EMPTY_MV)
        return 0U;
    if (voltage >= BATTERY_FULL_MV)
        return 100U;
    return (uint8_t)((voltage - BATTERY_EMPTY_MV) * 100U / (BATTERY_FULL_MV - BATTERY_EMPTY_MV));
}

void Battery_Update(void)
{
    uint32_t sense_sum = 0U;
    uint32_t reference_sum = 0U;
    uint32_t sense_count = 0U;
    uint32_t reference_count = 0U;
    for (unsigned int i = 0; i < SAMPLE_COUNT; ++i)
    {
        uint16_t raw;
        if (read_adc(ADC_CHANNEL_12, &raw))
        {
            sense_sum += raw;
            ++sense_count;
        }
        if (read_adc(ADC_CHANNEL_VREFINT, &raw))
        {
            reference_sum += raw;
            ++reference_count;
        }
    }

    BatterySample sample = {0};
    if (sense_count != 0U)
        sample.sense_raw = (uint16_t)(sense_sum / sense_count);
    if (reference_count != 0U)
        sample.reference_raw = (uint16_t)(reference_sum / reference_count);

    if (sense_count != 0U && sample.reference_raw != 0U)
    {
        uint32_t calibration = *VREFINT_CAL_ADDR;
        if (calibration < 1000U || calibration > 2000U)
            calibration = (1210U * ADC_COUNTS + VREFINT_CAL_VREF / 2U) / VREFINT_CAL_VREF;

        const uint32_t vdda_mv = (VREFINT_CAL_VREF * calibration) / sample.reference_raw;
        if (vdda_mv >= 1800U && vdda_mv <= 3650U)
        {
            const uint32_t voltage = ((uint32_t)sample.sense_raw * vdda_mv * BATTERY_DIVIDER
                                      + ADC_COUNTS / 2U) / ADC_COUNTS;
            sample.voltage_mv = (uint16_t)voltage;
            sample.percent = battery_percent(voltage);
            sample.valid = true;
        }
    }

    taskENTER_CRITICAL();
    latest_battery = sample;
    taskEXIT_CRITICAL();
}

BatterySample Battery_GetSample(void)
{
    taskENTER_CRITICAL();
    const BatterySample sample = latest_battery;
    taskEXIT_CRITICAL();
    return sample;
}
