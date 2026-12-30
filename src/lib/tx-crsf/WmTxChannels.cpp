#include "targets.h"
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)

#include "TXModuleEndpoint.h"
#include "rxtx_intf.h"
#include "CRSFHandset.h"
#include "device.h"
#include "OTA.h"
#if defined(WMRXTX_ANALOG)
#include "WmAnalogArming.h"
#include "WmAnalog.h"
#endif

void TXModuleEndpoint::RcPacketToChannelsData(const crsf_header_t *message, const uint8_t offset
#if defined(WMRXTX_ANALOG)
                                               , WmAnalogArming::RcInput input
#endif
)
{
#if defined(WMRXTX_ANALOG)
    uint8_t rcPacketChannels = CRSF_NUM_CHANNELS;
    uint8_t rcPacketIndex = 0;
    uint8_t rcPacketOffset = offset;
    if (offset < 16) {
#if defined(WMI2C_ADS1015) || (defined(PLATFORM_ESP32) && defined(WMESPNOW))
        const uint8_t maxAdcChannels = WmAnalog::localInputCount();
#else
        const uint8_t maxAdcChannels = std::min(MAX_ADC_CHANNELS, GPIO_PIN_ADC_INPUTS_COUNT);
#endif
        rcPacketChannels -= maxAdcChannels;
        rcPacketIndex = maxAdcChannels;
        rcPacketOffset = maxAdcChannels;
    }
#endif

    const auto payload = (uint8_t *)message + sizeof(crsf_header_t);
    constexpr unsigned srcBits = 11;
    constexpr unsigned dstBits = 11;
    constexpr unsigned inputChannelMask = (1 << srcBits) - 1;
    constexpr unsigned precisionShift = dstBits - srcBits;
    uint32_t localChannelData[CRSF_NUM_CHANNELS];
    uint8_t bitsMerged = 0;
    uint32_t readValue = 0;
    unsigned readByteIndex = 0;
    // Code from BetaFlight rx/crsf.cpp / bitpacker_unpack.
    for (uint32_t &n : localChannelData)
    {
        while (bitsMerged < srcBits)
        {
            const uint8_t readByte = payload[readByteIndex++];
            readValue |= ((uint32_t)readByte) << bitsMerged;
            bitsMerged += 8;
        }
        n = (readValue & inputChannelMask) << precisionShift;
        readValue >>= srcBits;
        bitsMerged -= srcBits;
    }

    // Only the base frame applies overrides and carries the arming state.
    if (offset == 0)
    {
        handset->PerformChannelOverrides(localChannelData, CRSF_NUM_CHANNELS, 0);

        bool armCmd;
        if (message->frame_size == CRSF_FRAME_SIZE(sizeof(crsf_channels_t)))
        {
            armCmd = CRSF_to_BIT(localChannelData[AUX1]);
        }
        else
        {
            const uint8_t status = payload[readByteIndex];
            if (status & CRSF_CHANNELS_STATUS_ARMING_MODE_CH5)
                armCmd = CRSF_to_BIT(localChannelData[AUX1]);
            else
                armCmd = status & CRSF_CHANNELS_STATUS_ARMED;
        }

#if defined(WMRXTX_ANALOG)
        WmAnalogArming::observe(input, armCmd, millis());
        if (rcPacketIndex) {
            armCmd = WmAnalogArming::activeArmed(millis());
        }
#endif
        if (isArmed != armCmd)
        {
            isArmed = armCmd;
#if defined(PLATFORM_ESP32)
            devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
#endif
        }
    }

#if defined(WMRXTX_ANALOG)
    if (input != WmAnalogArming::RcInput::SerialArmingOnly) {
        if (offset == 0 && rcPacketIndex && WmAnalogArming::sourceChanged(input))
            WmAnalog::applyRemoteFallback(rcPacketIndex);
        handset->RCDataReceived(&localChannelData[rcPacketIndex], rcPacketChannels, rcPacketOffset);
    }
#else
    handset->RCDataReceived(localChannelData, CRSF_NUM_CHANNELS, offset);
#endif
}
#endif
