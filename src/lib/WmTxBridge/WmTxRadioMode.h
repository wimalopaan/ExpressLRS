#pragma once

#include <array>
#include <initializer_list>

namespace WmTxBridge
{
enum class RadioMode
{
    Invalid,
    Transmitter,
    Bridge
};

inline RadioMode classifyRadioMode(const bool bridgeEnabled,
                                   const std::array<int, 5> &primary,
                                   const std::array<int, 2> &secondary,
                                   const std::initializer_list<int> optional)
{
    bool any = false;
    bool complete = true;
    for (const int pin : primary)
    {
        if (pin < -1)
            return RadioMode::Invalid;
        any |= pin >= 0;
        complete &= pin >= 0;
    }
    for (const int pin : secondary)
    {
        if (pin < -1)
            return RadioMode::Invalid;
        any |= pin >= 0;
    }
    for (const int pin : optional)
    {
        if (pin < -1)
            return RadioMode::Invalid;
        any |= pin >= 0;
    }
    const bool secondaryIncomplete = (secondary[0] >= 0) != (secondary[1] >= 0);
    if (!any)
        return bridgeEnabled ? RadioMode::Bridge : RadioMode::Invalid;
    if (!complete || secondaryIncomplete)
        return RadioMode::Invalid;
    return RadioMode::Transmitter;
}
}
