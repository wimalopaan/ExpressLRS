#pragma once

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMESPNOW)

#include "device.h"
#if defined(WMRXTX_ANALOG)
#include "WmTxRadioMode.h"
class CRSFConnector;
#endif

namespace WmTxEspNow
{
#if defined(WMRXTX_ANALOG)
extern WmTxBridge::StartupSelection startup;
extern std::atomic<bool> analogReady;
extern std::atomic<uint32_t> wirelessRcMicros;
bool isWirelessConnector(const CRSFConnector *connector);
#endif
bool selectRadioMode();
bool bridgeMode();
bool bridgeConnected();
bool radioEnabled();
bool stopped();
bool serialSelected();
void serialReceived(uint8_t frameType);
bool serialDisconnected();
void setConnectionCallbacks(void (*connected)(), void (*disconnected)());
}

extern device_t TX_ESPNOW_device;

#endif
