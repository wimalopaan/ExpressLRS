#pragma once

#include "targets.h"

namespace WmWeb
{
enum class LinkActiveAction { Continue, StopRadio, Reject };

#if defined(WMEXTENSION) && defined(TARGET_RX) && \
    (defined(WMESPNOW) || (defined(WMMULTISWITCH) && defined(PLATFORM_ESP32)))
LinkActiveAction linkActiveAction();
#else
inline LinkActiveAction linkActiveAction() { return LinkActiveAction::Continue; }
#endif

#if defined(WMEXTENSION) && defined(WMESPNOW) && (defined(TARGET_RX) || defined(TARGET_TX))
bool waitForEspNow();
bool retryWifiEvent();
#else
inline bool waitForEspNow() { return false; }
inline bool retryWifiEvent() { return false; }
#endif

#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(TARGET_RX) && defined(PLATFORM_ESP32)
uint16_t pwmFeatures(unsigned channel, int8_t pin);
#else
inline uint16_t pwmFeatures(unsigned, int8_t) { return 0; }
#endif

#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32) && \
    defined(WMESCAPE32_USE_SIMULTANEOUSLY) && defined(TARGET_RX)
void radioStopped();
#else
inline void radioStopped() {}
#endif
}
