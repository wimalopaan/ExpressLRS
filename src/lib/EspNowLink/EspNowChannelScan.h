#pragma once

#include <cstdint>

class EspNowChannelScan
{
public:
    // Dwell longer than a master cycle with four reply timeouts.
    static constexpr uint32_t DwellUs = 250000;

    void reset(uint32_t now, uint8_t channel)
    {
        lastAttempt = now;
        candidate = channel;
    }

    uint8_t next(uint32_t now, uint8_t first, uint8_t last, bool hasMaster, bool sending,
                 uint32_t dwell = DwellUs)
    {
        if (hasMaster || sending || first == last || uint32_t(now - lastAttempt) < dwell)
            return 0;
        const uint8_t channel = candidate >= last ? first : candidate + 1;
        reset(now, channel);
        return channel;
    }

private:
    uint32_t lastAttempt = 0;
    uint8_t candidate = 0;
};
