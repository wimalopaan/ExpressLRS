#pragma once

#include "targets.h"
#include "device.h"

constexpr int ADC_READING_PERIOD_MS = 20;

enum adc_reading {
    ADC_JOYSTICK,
    ADC_PA_PDET,
    ADC_MAX_DEVICES
};

extern int getADCReading(adc_reading reading);
extern device_t ADC_device;
