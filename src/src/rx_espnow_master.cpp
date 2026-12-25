#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)

#include "rx_espnow.h"

#include "CRSFRouter.h"
#include "OTA.h"
#include "RXEndpoint.h"
#include "common.h"
#include "config.h"
#include "devServoOutput.h"
#include "logging.h"
#include "rx-serial/devSerialIO.h"
#include "wm_rx_output.h"
#if defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

static_assert(EspNowProtocol::RcChannels == CRSF_NUM_CHANNELS, "RC channel count mismatch");

extern int8_t SwitchModePending;
extern RXEndpoint crsfReceiver;
extern RxConfig config;
extern bool webserverPreventAutoStart;

bool EspNowConnector::enabled()
{
    return true;
}

bool EspNowConnector::selectRadioMode()
{
    return true;
}

bool EspNowConnector::initialize()
{
    return true;
}

void EspNowConnector::prepareTick()
{
    uint32_t channels[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS];
    bool armed = false;
    const bool bridge = WmRxOutput::copyBridgeChannels(channels, false, &armed);
    bool valid = bridge;
    if (!valid)
    {
        valid = connectionState == connected && connectionHasModelMatch && !SwitchModePending;
        const unsigned requiredChannels = OtaNumChannels;
        for (unsigned i = 0; i < EspNowProtocol::RcChannels; ++i)
        {
            channels[i] = (i < requiredChannels || i == 13) ? ChannelData[i] : CRSF_CHANNEL_VALUE_UNSET;
            if (i < requiredChannels && channels[i] == CRSF_CHANNEL_VALUE_UNSET)
                valid = false;
        }
        armed = isArmed;
    }
    link.setChannels(EspNowProtocol::packChannels(channels, armed), valid);
#if defined(WMCRSF_CHAN_EXT)
    if (bridge && channels[CRSF_NUM_CHANNELS] != CRSF_CHANNEL_VALUE_UNSET)
    {
        auto extended = EspNowProtocol::packChannels(channels + CRSF_NUM_CHANNELS, armed);
        extended.data[2] = CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED;
        EspNowProtocol::updateCrc(extended);
        if (!link.setExtendedChannels(extended, true))
            ERRLN("ESP-NOW invalid extended control channels");
    }
    else
        link.setExtendedChannels({}, false);
#endif
}

void EspNowConnector::deliver(EspNowProtocol::Frame &frame, const uint32_t receivedAt)
{
    auto *message = reinterpret_cast<crsf_header_t *>(frame.data.data());
    if (frame.sourceSlot == EspNowProtocol::MaxSlaves - 1)
    {
        if (frame.sourceSlot != controlPeer || !WmRxOutput::controlPaired())
            return;
        if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
        {
            uint32_t channels[EspNowProtocol::RcChannels];
            frame.channelMask = 0xffff;
            const bool armed = EspNowProtocol::unpackChannels(frame, channels);
            if (WmRxOutput::setChannels(channels, armed, receivedAt))
                devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
            updateConnection(micros());
            if (WmRxOutput::bridgeActive())
                sendImmediateBridgeRC();
            return;
        }
#if defined(WMCRSF_CHAN_EXT)
        if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED)
        {
            uint32_t channels[EspNowProtocol::RcChannels];
            frame.channelMask = 0xffff;
            EspNowProtocol::unpackChannels(frame, channels);
            WmRxOutput::setExtraChannels(channels, receivedAt);
            if (WmRxOutput::bridgeActive())
                sendImmediateBridgeRC();
            return;
        }
#endif
        if (message->type >= CRSF_FRAMETYPE_DEVICE_PING)
        {
            const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
            if (extended->orig_addr >= EspNowProtocol::SlaveAddressBase &&
                extended->orig_addr < EspNowProtocol::SlaveAddressBase + EspNowProtocol::MaxSlaves)
            {
                ERRLN("ESP-NOW control origin conflicts with a receiver alias");
                return;
            }
            controlOrigins.insert(extended->orig_addr);
            addDevice(extended->orig_addr);
            WmRxOutput::addControlOrigin(extended->orig_addr);
            if (message->type == CRSF_FRAMETYPE_COMMAND &&
                message->frame_size >= CRSF_EXT_FRAME_SIZE(3) &&
                extended->payload[0] == CRSF_COMMAND_SUBCMD_RX &&
                extended->payload[1] == CRSF_COMMAND_MODEL_SELECT_ID)
            {
                WmRxOutput::setModel(extended->payload[2]);
                return;
            }
            if (message->type == CRSF_FRAMETYPE_COMMAND &&
                message->frame_size >= CRSF_EXT_FRAME_SIZE(2) &&
                extended->payload[0] == CRSF_COMMAND_CC &&
                (extended->dest_addr == CRSF_ADDRESS_CRSF_RECEIVER ||
                 extended->dest_addr == CRSF_ADDRESS_BROADCAST))
            {
                const uint8_t size = message->frame_size - 4;
                const uint8_t command = extended->payload[1];
                const unsigned expected = command == CRSF_SUBCMD_CC_SETCHANNEL ? 2 + CRSF_EXTRA_CHANNELS :
                                          command == CRSF_SUBCMD_CC_SETCHANNEL_EXT ? 3 + CRSF_EXTRA_CHANNELS : 0;
                if (!expected || size < expected)
                {
                    ERRLN("ESP-NOW control invalid channel command");
                    return;
                }
                uint32_t channels[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS]{};
                crsfReceiver.decodeBridgeChannels(extended->payload, size, channels);
                WmRxOutput::setExtraChannels(channels + CRSF_NUM_CHANNELS, receivedAt);
                if (extended->dest_addr == CRSF_ADDRESS_BROADCAST)
                    link.enqueue(frame.data.data(), frame.size, frame.sourceSlot);
                if (WmRxOutput::bridgeActive())
                    sendImmediateBridgeRC();
                return;
            }
            if (extended->dest_addr != CRSF_ADDRESS_CRSF_RECEIVER &&
                !link.enqueue(frame.data.data(), frame.size, frame.sourceSlot))
                ERRLN("ESP-NOW control frame could not be forwarded to receiver slaves");
        }
    }
    else if (WmRxOutput::controlPaired())
    {
        const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
        const bool broadcast = message->type < CRSF_FRAMETYPE_DEVICE_PING ||
                               extended->dest_addr == CRSF_ADDRESS_BROADCAST;
        const bool toControl = !broadcast && WmRxOutput::controlOwnsAddress(extended->dest_addr);
        if ((broadcast || toControl) && !link.enqueueForControl(frame.data.data(), frame.size))
            ERRLN("ESP-NOW slave frame could not be forwarded to control");
        if (toControl)
            return;
    }
    crsfRouter.processMessage(this, message);
#ifdef HAS_WM_MULTISWITCH
    // The router does not forward to the ingress connector.
    if (frame.sourceSlot != EspNowProtocol::ControlSlot && WmMultiSwitch::isModuleFrame(message))
        link.enqueue(frame.data.data(), frame.size, frame.sourceSlot);
#endif
}

void EspNowConnector::updateConnection(const uint32_t)
{
    link.setControlAllowed(WmRxOutput::controlAllowed());
    const uint8_t peer = link.controlSlot();
    const uint32_t generation = link.controlGeneration();
    if (peer != controlPeer || generation != controlGeneration)
    {
        for (const auto address : controlOrigins)
            removeDevice(address);
        controlOrigins.clear();
        controlPeer = peer;
        controlGeneration = generation;
        WmRxOutput::setPeer(peer != EspNowProtocol::NoSlot, generation);
    }
    if (peer != EspNowProtocol::NoSlot && WmRxOutput::controlAllowed())
    {
        webserverPreventAutoStart = true;
        if (config.GetPowerOnCounter() != 0)
            config.SetPowerOnCounter(0);
    }
    const bool paired = WmRxOutput::controlPaired();
    const bool active = WmRxOutput::bridgeActive();
    if (paired != controlPaired || active != controlActive)
    {
        controlPaired = paired;
        controlActive = active;
        devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
    }
}

void EspNowConnector::updatePeers()
{
    for (uint8_t i = 0; i < EspNowProtocol::MaxSlaves; ++i)
    {
        const auto &peer = link.peerMac(i);
        if (knownPeers[i] != peer)
        {
            radio.removePeer(knownPeers[i]);
            const auto address = static_cast<crsf_addr_e>(EspNowProtocol::slaveAddress(i));
            removeDevice(address);
            if (peer != EspNowProtocol::Mac{} && i != link.controlSlot())
                addDevice(address);
            knownPeers[i] = peer;
            DBGLN("ESP-NOW slot %u address %02x: %02x:%02x:%02x:%02x:%02x:%02x",
                  i, address, peer[0], peer[1], peer[2], peer[3], peer[4], peer[5]);
        }
    }
}
#endif
