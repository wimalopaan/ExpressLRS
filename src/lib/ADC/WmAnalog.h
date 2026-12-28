#pragma once

#include "targets.h"

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include <stdint.h>
#ifdef WMI2C_ADS1015
#include "WmI2cInputs.h"
#endif

namespace WmAnalog
{
bool initialize();
bool start();
void sample(bool initial = false);
#ifdef WMI2C_ADS1015
uint8_t localInputCount();
#endif
}

void startInputCalibration();
bool isInputCalbrationRunning();
void setAnalogDeadband(uint16_t value);
void setAnalogFilter(uint16_t value);
void setGaugeMin(uint16_t value);
void setGaugeMax(uint16_t value);
void setGaugeScale(uint16_t value);
#endif
