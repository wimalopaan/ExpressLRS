#pragma once

#include "device.h"

extern device_t WIFI_device;

extern volatile bool wifiModeActive;

void stopRadioForWifi();
void setWifiUpdateMode();
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
bool setWifiUpdateModeFromCrsf();
#endif
