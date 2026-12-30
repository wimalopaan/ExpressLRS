#pragma once

#include <stdint.h>

namespace WmAnalogPinPolicy
{
inline bool isAdc2Channel(int channel, int channelsPerUnit)
{
    return channel >= channelsPerUnit;
}

template<typename Pin, typename ChannelForPin>
bool wifiCompatible(const Pin *pins, int count, int channelsPerUnit, ChannelForPin channelForPin)
{
    for (int i = 0; i < count; ++i)
        if (isAdc2Channel(channelForPin(pins[i]), channelsPerUnit))
            return false;
    return true;
}

inline bool rfAllowed(bool airport, bool compatible)
{
    return airport || compatible;
}
}
