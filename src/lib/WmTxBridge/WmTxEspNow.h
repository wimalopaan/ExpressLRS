#pragma once

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMESPNOW)

#include "device.h"

namespace WmTxEspNow
{
bool selectRadioMode();
bool bridgeMode();
bool radioEnabled();
bool stopped();
bool serialSelected();
void serialReceived(uint8_t frameType);
bool serialDisconnected();
void setConnectionCallbacks(void (*connected)(), void (*disconnected)());
}

extern device_t TX_ESPNOW_device;

#endif
