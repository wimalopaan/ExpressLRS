#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)

#include "rx_espnow.h"

#include "CRSFRouter.h"
#include "OTA.h"
#include "common.h"
#include "logging.h"
#if defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

static_assert(EspNowProtocol::RcChannels == CRSF_NUM_CHANNELS, "RC channel count mismatch");

extern int8_t SwitchModePending;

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
    uint32_t channels[EspNowProtocol::RcChannels];
    bool valid = connectionState == connected && connectionHasModelMatch && !SwitchModePending;
    const unsigned requiredChannels = OtaNumChannels;
    for (unsigned i = 0; i < EspNowProtocol::RcChannels; ++i)
    {
        channels[i] = (i < requiredChannels || i == 13) ? ChannelData[i] : CRSF_CHANNEL_VALUE_UNSET;
        if (i < requiredChannels && channels[i] == CRSF_CHANNEL_VALUE_UNSET)
            valid = false;
    }
    link.setChannels(EspNowProtocol::packChannels(channels, isArmed), valid);
}

void EspNowConnector::deliver(EspNowProtocol::Frame &frame)
{
    auto *message = reinterpret_cast<crsf_header_t *>(frame.data.data());
    crsfRouter.processMessage(this, message);
#ifdef HAS_WM_MULTISWITCH
    // The router does not forward to the ingress connector.
    if (WmMultiSwitch::isModuleFrame(message))
        link.enqueue(frame.data.data(), frame.size, frame.sourceSlot);
#endif
}

void EspNowConnector::updateConnection(const uint32_t)
{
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
            if (peer != EspNowProtocol::Mac{})
                addDevice(address);
            knownPeers[i] = peer;
            DBGLN("ESP-NOW slot %u address %02x: %02x:%02x:%02x:%02x:%02x:%02x",
                  i, address, peer[0], peer[1], peer[2], peer[3], peer[4], peer[5]);
        }
    }
}
#endif
