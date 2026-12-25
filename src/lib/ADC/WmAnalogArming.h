#pragma once

#include <atomic>
#include <stdint.h>

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
#include "WmTxEspNow.h"
#endif

namespace WmAnalogArming
{
enum class RcInput
{
    Serial,
    SerialArmingOnly,
    Wireless,
    Other
};

class SourceState
{
public:
    void observe(bool armed, uint32_t now)
    {
        state.store(armed ? 1U : now << 1, std::memory_order_release);
    }

    __attribute__((always_inline)) inline bool armed(uint32_t now)
    {
        uint32_t value = state.load(std::memory_order_acquire);
        if (value & 1U)
            return true;
        const uint32_t age = (now - (value >> 1)) & 0x7fffffffU;
        if (age < 100)
            return false;
        // A concurrent fresh update may be discarded, which is conservatively armed.
        state.store(1U, std::memory_order_release);
        return true;
    }

private:
    std::atomic<uint32_t> state{1};
};

__attribute__((always_inline)) inline SourceState &serialState()
{
    static SourceState state;
    return state;
}

__attribute__((always_inline)) inline SourceState &wirelessState()
{
    static SourceState state;
    return state;
}

inline bool serialInput(RcInput input)
{
    return input == RcInput::Serial || input == RcInput::SerialArmingOnly;
}

inline void observe(RcInput input, bool armed, uint32_t now)
{
    if (serialInput(input))
        serialState().observe(armed, now);
    else if (input == RcInput::Wireless)
        wirelessState().observe(armed, now);
}

__attribute__((always_inline)) inline bool wirelessSelected()
{
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
    return WmTxEspNow::startup.source.load(std::memory_order_relaxed) == WmTxBridge::StartupSource::Wireless;
#else
    return false;
#endif
}

__attribute__((always_inline)) inline bool activeArmed(uint32_t now)
{
    return wirelessSelected() ? wirelessState().armed(now) : serialState().armed(now);
}
}
