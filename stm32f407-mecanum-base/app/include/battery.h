#ifndef MECANUM_BASE_BATTERY_H
#define MECANUM_BASE_BATTERY_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t sense_raw;
    uint16_t reference_raw;
    uint16_t voltage_mv;
    uint8_t percent;
    bool valid;
} BatterySample;

void Battery_Update(void);
BatterySample Battery_GetSample(void);

#endif
