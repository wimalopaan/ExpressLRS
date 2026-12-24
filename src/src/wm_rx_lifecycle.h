#pragma once

#include "device.h"

class CRSFRouter;
class RxConfig;

#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX)
extern device_t ESPNOW_device;
#define WM_RX_DEVICE_ENTRIES {&ESPNOW_device, 1},
#else
#define WM_RX_DEVICE_ENTRIES
#endif

namespace WmRx
{
#if defined(WMEXTENSION) && defined(TARGET_RX) && (defined(WMESPNOW) || defined(WMMULTISWITCH))
bool selectRadioMode();
bool configLoaded(RxConfig &config);
void registerConnectors(CRSFRouter &router);
void commitPending(RxConfig &config);
#else
inline bool selectRadioMode() { return true; }
inline bool configLoaded(RxConfig &) { return false; }
inline void registerConnectors(CRSFRouter &) {}
inline void commitPending(RxConfig &) {}
#endif
}
