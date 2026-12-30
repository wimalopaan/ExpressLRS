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
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include "WmAnalogArming.h"
#include "WmAnalogWifi.h"
#include "WmAnalog.h"
void refreshWmSafetyParameters();
#if defined(WMESPNOW)
#include "WmTxEspNow.h"
#endif
#endif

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
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    if (WmAnalogWifi::requiresCrsfAuthorization() && rejectUntrustedWifiWrite(connector, message))
        return true;
#endif
    if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
    {
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
        const bool fromSerial = CRSFHandset::isSerialConnector(connector);
        auto input = fromSerial ? WmAnalogArming::RcInput::Serial : WmAnalogArming::RcInput::Other;
#if defined(WMESPNOW)
        if (!WmTxEspNow::bridgeMode())
#endif
        {
#if defined(WMESPNOW)
            const bool fromWireless = WmTxEspNow::isWirelessConnector(connector);
            if (fromWireless)
                input = WmAnalogArming::RcInput::Wireless;
            if (!fromSerial && !fromWireless)
#else
            if (!fromSerial)
#endif
                return true;
            const auto baseSize = CRSF_FRAME_SIZE(sizeof(crsf_channels_t));
            if (message->frame_size != baseSize && message->frame_size != baseSize + 1)
            {
                ERRLN("Invalid serial CRSF channel frame length");
                return true;
            }
            if (WmAnalog::localInputCount() && input == WmAnalogArming::RcInput::Wireless &&
                WmAnalogArming::serialState().fresh(millis()))
                return true;
        }
#endif
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
#if defined(WMRXTX_ANALOG)
        RcPacketToChannelsData(message, 0, input);
#else
        RcPacketToChannelsData(message, 0);
#endif
#else
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
        RcPacketToChannelsData(message, input);
#else
        RcPacketToChannelsData(message);
#endif
#endif
        return true;    // do NOT forward channel data via CRSF, as we have 'magic' OTA encoding
    }
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    else if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED)
    {
#if defined(WMRXTX_ANALOG)
        const bool fromSerial = CRSFHandset::isSerialConnector(connector);
        auto input = fromSerial ? WmAnalogArming::RcInput::Serial : WmAnalogArming::RcInput::Other;
#if defined(WMESPNOW)
        const bool fromWireless = WmTxEspNow::isWirelessConnector(connector);
        if (fromWireless)
            input = WmAnalogArming::RcInput::Wireless;
#else
        const bool fromWireless = false;
#endif
        if (!fromSerial && !fromWireless)
            return true;
        if (message->frame_size != CRSF_FRAME_SIZE(sizeof(crsf_channels_t)) &&
            message->frame_size != CRSF_FRAME_SIZE(sizeof(crsf_channels_t)) + 1)
            return true;
        if (WmAnalog::localInputCount() && WmAnalogArming::selected(millis()) != input)
            return true;
        WmAnalogArming::observeExtended(input, millis());
        RcPacketToChannelsData(message, 16, input);
#else
        RcPacketToChannelsData(message, 16);
#endif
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
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
        if (packetType == CRSF_FRAMETYPE_PARAMETER_READ)
            refreshWmSafetyParameters();
#endif
#ifdef HAS_WM_I2C_INPUTS
        if (packetType == CRSF_FRAMETYPE_PARAMETER_READ &&
            extMessage->frame_size >= CRSF_EXT_FRAME_SIZE(2) && extMessage->payload[1] == 0)
            refreshWmI2cStatus(extMessage->payload[0]);
#endif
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

#if !(defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT))
void TXModuleEndpoint::RcPacketToChannelsData(const crsf_header_t *message
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
                                               , WmAnalogArming::RcInput input
#endif
)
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
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    WmAnalogArming::observe(input, armCmd, millis());
    if (WmAnalog::localInputCount())
        armCmd = WmAnalogArming::activeArmed(millis());
#endif
    if (isArmed != armCmd)
    {
        isArmed = armCmd;
#if defined(PLATFORM_ESP32)
        devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
#endif
    }

#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    if (input != WmAnalogArming::RcInput::SerialArmingOnly)
    {
#if defined(WMI2C_ADS1015) || (defined(PLATFORM_ESP32) && defined(WMESPNOW))
        const uint8_t localChannels = WmAnalog::localInputCount();
#else
        const uint8_t localChannels = std::min(MAX_ADC_CHANNELS, GPIO_PIN_ADC_INPUTS_COUNT);
#endif
        const uint8_t firstChannel = localChannels;
        if (localChannels && WmAnalogArming::sourceChanged(input))
            WmAnalog::applyRemoteFallback(firstChannel);
        handset->RCDataReceived(&localChannelData[firstChannel], CRSF_NUM_CHANNELS - firstChannel, firstChannel);
    }
#else
    handset->RCDataReceived(localChannelData, CRSF_NUM_CHANNELS);
#endif
}
#endif
