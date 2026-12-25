#pragma once

#include "WmAnalogArming.h"

namespace WmAnalogWifi
{
inline bool commandSourceAllowed(bool serial, bool wireless)
{
    return serial || (wireless && WmAnalogArming::wirelessSelected());
}

inline bool requiresCrsfAuthorization()
{
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
    return !WmTxEspNow::bridgeMode();
#else
    return true;
#endif
}

inline bool canStart(uint32_t now)
{
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
    const auto source = WmTxEspNow::startup.source.load();
    if (source == WmTxBridge::StartupSource::Waiting || source == WmTxBridge::StartupSource::StoppingWifi)
        return false;
#endif
    return !WmAnalogArming::activeArmed(now);
}
}
