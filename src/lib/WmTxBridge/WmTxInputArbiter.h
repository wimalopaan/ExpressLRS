#pragma once

#include <atomic>
#include <cstdint>

#include "crsf_protocol.h"

namespace WmTxBridge
{
enum class Input : uint8_t
{
    None,
    Serial,
    EspNow
};

class InputArbiter
{
public:
    static constexpr uint32_t SerialHoldMs = 100;

    bool acceptSerial(const uint8_t type, const bool analog, const uint32_t now)
    {
        return (!analog || type >= CRSF_FRAMETYPE_DEVICE_PING) && accept(Input::Serial, now);
    }

    bool accept(const Input input, const uint32_t now)
    {
        if (input == Input::Serial)
        {
            lastSerial = now;
            serialSeen = true;
            selected = input;
            return true;
        }
        if (input == Input::EspNow &&
            (!serialSeen || uint32_t(now - lastSerial) >= SerialHoldMs))
        {
            selected = input;
            return true;
        }
        return false;
    }

    bool acceptWireless(uint8_t type, bool preserveChannels, uint32_t now)
    {
        // Serial commands retain response priority without interrupting the selected RC stream.
        return accept(Input::EspNow, now) ||
               (preserveChannels && (type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
                                     || type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED
#endif
                                     ));
    }

    Input active() const { return selected.load(std::memory_order_relaxed); }

    void disconnected(const Input input)
    {
        if (input == Input::Serial)
            serialSeen = false;
        if (active() == input)
            selected = Input::None;
    }

private:
    std::atomic<Input> selected{Input::None};
    uint32_t lastSerial = 0;
    bool serialSeen = false;
};
}
