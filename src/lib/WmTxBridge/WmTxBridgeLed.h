#pragma once

#include <stdint.h>

namespace WmTxBridge
{
inline bool ledOn(const bool wifi, const bool connected, const uint32_t now)
{
    if (wifi)
        return (now / 100U) % 2U == 0;
    if (connected)
        return true;
    return (now / 500U) % 2U == 0;
}
}
