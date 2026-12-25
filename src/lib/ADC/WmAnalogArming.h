#pragma once

#include <atomic>
#include <stdint.h>

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
#include "WmTxEspNow.h"
#endif

namespace WmAnalogArming
{
class SerialState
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

__attribute__((always_inline)) inline SerialState &serialState()
{
    static SerialState state;
    return state;
}

__attribute__((always_inline)) inline SerialState &wirelessState()
{
    static SerialState state;
    return state;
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

inline bool wifiCommandSourceAllowed(bool serial, bool wireless)
{
    return serial || (wireless && wirelessSelected());
}
}
