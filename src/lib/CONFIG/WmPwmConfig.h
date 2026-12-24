#pragma once

#include "common.h"

#if defined(WMEXTENSION) && defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

namespace WmPwmConfig
{
inline bool preservesMode(uint8_t mode)
{
#ifdef HAS_WM_MULTISWITCH
    if (mode == somMultiSwitch || mode == somMultiStatus)
        return true;
#endif
#if defined(WMEXTENSION)
    if (mode == somPwm)
        return true;
#endif
    return false;
}
}
