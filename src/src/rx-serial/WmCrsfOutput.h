#pragma once

#include "../wm_rx_channels.h"
#include "../wm_rx_output.h"

namespace WmCrsfOutput
{
class Frames
{
public:
    bool firstHigh(const uint32_t *channels)
    {
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT) && !defined(WMCRSF_NO_HIGH_CHANNELS) && !defined(WMCRSF_CH_OUT_CONCAT)
        const bool available = WmRxChannels::appendExtendedChannels(0, channels, WmRxOutput::bridgeActive());
        nextHigh &= available;
        const bool high = nextHigh;
        nextHigh = !nextHigh;
        return high;
#else
        (void)channels;
        return false;
#endif
    }

    bool sendSecond(const uint32_t *channels) const
    {
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT) && !defined(WMCRSF_NO_HIGH_CHANNELS) && defined(WMCRSF_CH_OUT_CONCAT)
        return WmRxChannels::appendExtendedChannels(0, channels, WmRxOutput::bridgeActive());
#else
        (void)channels;
        return false;
#endif
    }

private:
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT) && !defined(WMCRSF_NO_HIGH_CHANNELS) && !defined(WMCRSF_CH_OUT_CONCAT)
    bool nextHigh = false;
#endif
};
}
