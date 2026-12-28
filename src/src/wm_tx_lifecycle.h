#pragma once

#include <stdint.h>

class Stream;

namespace WmTxLifecycle
{
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
void initializeArming();
void updateArming(uint32_t now);
#else
inline void initializeArming() {}
inline void updateArming(uint32_t) {}
#endif

#if defined(TARGET_TX) && defined(WMEXTENSION) && (defined(WMESPNOW) || defined(WMRXTX_ANALOG))
bool selectMode();
#else
inline bool selectMode() { return true; }
#endif

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMESPNOW)
bool standalone();
void registerStandaloneDevices(bool validRadioMode);
bool setupBridgeSerial(Stream *&usb, Stream *&backpack);
#else
inline bool standalone() { return false; }
inline void registerStandaloneDevices(bool) {}
inline bool setupBridgeSerial(Stream *&, Stream *&) { return false; }
#endif

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRXTX_ANALOG)
bool takeReadyInput();
#else
inline bool takeReadyInput() { return false; }
#endif
}
