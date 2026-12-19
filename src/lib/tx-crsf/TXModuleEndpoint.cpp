#include "TXModuleEndpoint.h"

#include "rxtx_intf.h"
#include "CRSFRouter.h"
#include "CRSFHandset.h"
#include "logging.h"

#include "FHSS.h"
#include "device.h"
#include "msp.h"
#include "msptypes.h"
#include "config.h"

#if defined(PLATFORM_ESP32)
RTC_DATA_ATTR int rtcModelId = 0;
#endif

void ModelUpdateReq();

// static void RcPacketToChannelsData_Test(const crsf_header_t *message, const uint8_t offset);

void TXModuleEndpoint::begin()
{
#if defined(PLATFORM_ESP32)
    if (esp_reset_reason() != ESP_RST_POWERON)
    {
        modelId = rtcModelId;
        ModelUpdateReq();
    }
#endif
    registerParameters();
}

bool TXModuleEndpoint::handleRaw(const CRSFConnector *connector, const crsf_header_t *message)
{
    if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
    {
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
        RcPacketToChannelsData(message, 0);
#else
        RcPacketToChannelsData(message);
#endif
        return true;    // do NOT forward channel data via CRSF, as we have 'magic' OTA encoding
    }
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    else if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED)
    {
        RcPacketToChannelsData(message, 16);
        return true;    // do NOT forward channel data via CRSF, as we have 'magic' OTA encoding
    }
#endif
    return false;
}

void TXModuleEndpoint::handleMessage(const crsf_header_t *message)
{
    const crsf_frame_type_e packetType = message->type;

    const auto extMessage = (crsf_ext_header_t *)message;
    if (handleRxTxMessage(message))
    {
        return;
    }

    // Enter Binding Mode
    if (packetType == CRSF_FRAMETYPE_COMMAND
        && extMessage->frame_size >= 6 // official CRSF has 7 bytes with two CRCs
        && extMessage->payload[0] == CRSF_COMMAND_SUBCMD_RX
        && extMessage->payload[1] == CRSF_COMMAND_SUBCMD_RX_BIND)
    {
        EnterBindingModeSafely();
    }
    else if (packetType == CRSF_FRAMETYPE_COMMAND
        && extMessage->payload[0] == CRSF_COMMAND_SUBCMD_RX
        && extMessage->payload[1] == CRSF_COMMAND_MODEL_SELECT_ID)
    {
        modelId = extMessage->payload[2];
#if defined(PLATFORM_ESP32)
        rtcModelId = modelId;
#endif
        ModelUpdateReq();
    }
    else if (packetType == CRSF_FRAMETYPE_DEVICE_PING)
    {
        parameterUpdateReq(extMessage->orig_addr, packetType, 0, nullptr, 0);
    }
    else if (extMessage->frame_size >= CRSF_EXT_FRAME_SIZE(1) &&
             (packetType == CRSF_FRAMETYPE_PARAMETER_READ || packetType == CRSF_FRAMETYPE_PARAMETER_WRITE))
    {
        if (packetType == CRSF_FRAMETYPE_PARAMETER_WRITE)
        {
            if (extMessage->payload[0] == 0)
            {
                // special case for elrs linkstat request
                DBGVLN("ELRS status request");
                sendELRSstatus(extMessage->orig_addr);
            }
            else if (extMessage->payload[0] == 0x2E)
            {
                supressCriticalErrors();
            }
        }
        parameterUpdateReq(extMessage->orig_addr, packetType, extMessage->payload[0],
            extMessage->payload + 1, extMessage->frame_size - CRSF_EXT_FRAME_SIZE(1));
    }
}

#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
void TXModuleEndpoint::RcPacketToChannelsData(const crsf_header_t *message, const uint8_t offset = 0) // data is packed as 11 bits per channel
{
#if defined(WMRXTX_ANALOG)
    // rcPacketIndex: first used entry of localChannelData; rcPacketOffset: destination in ChannelData
    uint8_t rcPacketChannels = CRSF_NUM_CHANNELS;
    uint8_t rcPacketIndex = 0;
    uint8_t rcPacketOffset = offset;
    if (offset < 16) {
        const uint8_t maxAdcChannels = std::min(MAX_ADC_CHANNELS, GPIO_PIN_ADC_INPUTS_COUNT);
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

           // code from BetaFlight rx/crsf.cpp / bitpacker_unpack
    uint8_t bitsMerged = 0;
    uint32_t readValue = 0;
    unsigned readByteIndex = 0;
    for (uint32_t & n : localChannelData)
    {
        while (bitsMerged < srcBits)
        {
            const uint8_t readByte = payload[readByteIndex++];
            readValue |= ((uint32_t) readByte) << bitsMerged;
            bitsMerged += 8;
        }
        //printf("rv=%x(%x) bm=%u\n", readValue, (readValue & inputChannelMask), bitsMerged);
        n = (readValue & inputChannelMask) << precisionShift;
        readValue >>= srcBits;
        bitsMerged -= srcBits;
    }

    // like without WMCRSF_CHAN_EXT: overrides (e.g. headtracking) only see CH1-16, indexed from 0
    if (offset == 0)
    {
        handset->PerformChannelOverrides(localChannelData, CRSF_NUM_CHANNELS, 0);
    }
    //
    // sends channel data and also communicates commanded armed status in arming mode Switch.
    // frame len 24 -> arming mode CH5: use channel 5 value
    // frame len 25 -> use status byte for arming mode, commanded arming status
    //
    // ARMMODE_CH5 | ARMED | Meaning
    //      0      |   0   | Arm using Switch, not armed
    //      0      |   1   | Arm using Switch, is armed
    //      1      |   x   | Arm using CH5, armed/not armed depending on CH5 value
    //

    // only the base frame (CH1-16) carries the arming state; extended frames (offset 16) must not change it
    if (offset == 0)
    {
        bool armCmd;
        if (message->frame_size == CRSF_FRAME_SIZE(sizeof(crsf_channels_t)))
        {
            armCmd = CRSF_to_BIT(localChannelData[AUX1]);       // no status byte present, us CH5 to arm
        }
        else
        {
            const uint8_t status = payload[readByteIndex];
            if (status & CRSF_CHANNELS_STATUS_ARMING_MODE_CH5)
            {
                armCmd = CRSF_to_BIT(localChannelData[AUX1]);   // status byte present and Arm using CH5 selected
            }
            else
            {
                armCmd = status & CRSF_CHANNELS_STATUS_ARMED;   // status byte present and Arm using Switch selected
            }
        }

        // monitoring arming state
        if (isArmed != armCmd)
        {
            isArmed = armCmd;
#if defined(PLATFORM_ESP32)
            devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
#endif
        }
    }

#if defined(WMRXTX_ANALOG)
    handset->RCDataReceived(&localChannelData[rcPacketIndex], rcPacketChannels, rcPacketOffset);
#else 
    handset->RCDataReceived(localChannelData, CRSF_NUM_CHANNELS, offset);
#endif
}
#else
void TXModuleEndpoint::RcPacketToChannelsData(const crsf_header_t *message) // data is packed as 11 bits per channel
{
    const auto payload = (uint8_t *)message + sizeof(crsf_header_t);
    constexpr unsigned srcBits = 11;
    constexpr unsigned dstBits = 11;
    constexpr unsigned inputChannelMask = (1 << srcBits) - 1;
    constexpr unsigned precisionShift = dstBits - srcBits;

    uint32_t localChannelData[CRSF_NUM_CHANNELS];

           // code from BetaFlight rx/crsf.cpp / bitpacker_unpack
    uint8_t bitsMerged = 0;
    uint32_t readValue = 0;
    unsigned readByteIndex = 0;
    for (uint32_t & n : localChannelData)
    {
        while (bitsMerged < srcBits)
        {
            const uint8_t readByte = payload[readByteIndex++];
            readValue |= ((uint32_t) readByte) << bitsMerged;
            bitsMerged += 8;
        }
        //printf("rv=%x(%x) bm=%u\n", readValue, (readValue & inputChannelMask), bitsMerged);
        n = (readValue & inputChannelMask) << precisionShift;
        readValue >>= srcBits;
        bitsMerged -= srcBits;
    }

    handset->PerformChannelOverrides(localChannelData, CRSF_NUM_CHANNELS);

    //
    // sends channel data and also communicates commanded armed status in arming mode Switch.
    // frame len 24 -> arming mode CH5: use channel 5 value
    // frame len 25 -> use status byte for arming mode, commanded arming status
    //
    // ARMMODE_CH5 | ARMED | Meaning
    //      0      |   0   | Arm using Switch, not armed
    //      0      |   1   | Arm using Switch, is armed
    //      1      |   x   | Arm using CH5, armed/not armed depending on CH5 value
    //

    bool armCmd;
    if (message->frame_size == CRSF_FRAME_SIZE(sizeof(crsf_channels_t)))
    {
        armCmd = CRSF_to_BIT(localChannelData[AUX1]);       // no status byte present, us CH5 to arm
    }
    else
    {
        const uint8_t status = payload[readByteIndex];
        if (status & CRSF_CHANNELS_STATUS_ARMING_MODE_CH5)
        {
            armCmd = CRSF_to_BIT(localChannelData[AUX1]);   // status byte present and Arm using CH5 selected
        }
        else
        {
            armCmd = status & CRSF_CHANNELS_STATUS_ARMED;   // status byte present and Arm using Switch selected
        }
    }

    // monitoring arming state
    if (isArmed != armCmd)
    {
        isArmed = armCmd;
#if defined(PLATFORM_ESP32)
        devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
#endif
    }

#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    // the first ADC channels of ChannelData are owned by devADC
    const uint8_t maxAdcChannels = std::min(MAX_ADC_CHANNELS, GPIO_PIN_ADC_INPUTS_COUNT);
    handset->RCDataReceived(&localChannelData[maxAdcChannels], CRSF_NUM_CHANNELS - maxAdcChannels, maxAdcChannels);
#else
    handset->RCDataReceived(localChannelData, CRSF_NUM_CHANNELS);
#endif
}
#endif
