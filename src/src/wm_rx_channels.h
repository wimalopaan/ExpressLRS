#pragma once

#include "OTA.h"
#include "common.h"
#include "wm_rx_output.h"

#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
#include "RxRadioMode.h"
#endif

namespace WmRxChannels
{
#if defined(WMEXTENSION)
static constexpr unsigned serialChannelCount = CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS;
#else
static constexpr unsigned serialChannelCount = CRSF_NUM_CHANNELS;
#endif

static inline bool channelInCurrentMode(uint8_t channel, const uint32_t *channelData, bool bridge = false)
{
    if (bridge)
        return channelData[channel] != CRSF_CHANNEL_VALUE_UNSET;
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
    if (isEspNowSlaveMode())
        return channelData[channel] != CRSF_CHANNEL_VALUE_UNSET;
#else
    (void)channelData;
#endif
    return OtaIsChannelInCurrentMode(channel);
}

static inline uint32_t appendExtendedChannels(uint32_t channels, const uint32_t *channelData, bool bridge = false)
{
#if defined(WMEXTENSION)
    if (bridge)
    {
        for (uint8_t ch = CRSF_NUM_CHANNELS; ch < serialChannelCount; ++ch)
            if (channelData[ch] != CRSF_CHANNEL_VALUE_UNSET)
                channels |= 1U << ch;
        return channels;
    }
#endif
    (void)bridge;
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    if (OtaNumChannels > CRSF_NUM_CHANNELS
#if defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
        || isEspNowSlaveMode()
#endif
    )
    {
        for (uint8_t ch = CRSF_NUM_CHANNELS; ch < CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS; ++ch)
        {
            if (channelData[ch] != CRSF_CHANNEL_VALUE_UNSET)
                channels |= 1U << ch;
        }
    }
#else
    (void)channelData;
#endif
    return channels;
}

static inline bool ICACHE_RAM_ATTR serialFrameStale(const uint32_t *channelData)
{
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
    if (isEspNowSlaveMode())
        return !connectionHasModelMatch;
#endif
    return !OtaIsChannelDataComplete(channelData);
}
}
