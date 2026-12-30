#pragma once

#include "targets.h"

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include <stdint.h>
#include <atomic>
#ifdef WMI2C_ADS1015
#include "WmI2cInputs.h"
#endif

namespace WmAnalog
{
bool initialize();
bool start();
void sample(bool initial = false);
extern std::atomic<bool> readyFlag;
inline bool ready() { return readyFlag.load(std::memory_order_relaxed); }
void setReady();
uint8_t localInputCount();
bool configured();
bool wifiCompatible();
bool rfAllowed();

// Configuration may set a CRSF fallback per remote-only channel before RF starts.
void setRemoteFallback(uint8_t channel, uint16_t value);
void applyRemoteFallback(uint8_t firstChannel = 0);
}

void startInputCalibration();
bool isInputCalbrationRunning();
void setAnalogDeadband(uint16_t value);
void setAnalogFilter(uint16_t value);
void setGaugeMin(uint16_t value);
void setGaugeMax(uint16_t value);
void setGaugeScale(uint16_t value);
#endif
