#if defined(WMEXTENSION) && defined(TARGET_RX)

#include "wm_rx_hooks.h"
#include "logging.h"

#if defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

namespace WmRx
{
namespace
{
void decodeSwitch(MultiSwitch &msw, const crsf_header_t *message)
{
    if (message->frame_size > CRSF_MAX_PACKET_LEN - 2) return;
    const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
#ifdef HAS_WM_MULTISWITCH
    if (ext->orig_addr != CRSF_ADDRESS_RADIO_TRANSMITTER) return;
#endif
    const auto *bytes = reinterpret_cast<const uint8_t *>(message);
    const uint8_t size = message->frame_size - 4;
    const bool validCommandCrc = crsfCommandCrc(bytes + 2, message->frame_size - 2) == ext->payload[size - 1];
    msw.decode(ext->payload, size, validCommandCrc);
}
}

void Commands::registerCallback(void (*callback)(const MultiSwitch *))
{
    DBGLN("RX reg cb");
    msw.registerCallback(callback);
}

#if defined(WMESPNOW) && !defined(WMESPNOW_SLAVE)
void Commands::decodeBridgeChannels(const uint8_t *payload, uint8_t size, uint32_t *channels)
{
    msw.decode(payload, size, false, channels);
}
#endif

bool Commands::handleWmRaw(const CRSFConnector *connector, const crsf_header_t *message)
{
#ifdef HAS_WM_MULTISWITCH
    if (message->type == CRSF_FRAMETYPE_COMMAND && message->frame_size >= 6)
    {
        const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
        if (ext->payload[0] == CRSF_COMMAND_SWITCH)
        {
            if (!WmMultiSwitch::acceptsRouterInput(connector)) return true;
            if (ext->dest_addr >= 0xc0 && ext->dest_addr <= 0xcf)
            {
#if defined(WMSUMDV3_SWITCH) || defined(WMRGBLED_SWITCH)
                decodeSwitch(msw, message);
#endif
                WmMultiSwitch::receive(message);
            }
        }
    }
#else
    (void)connector;
    (void)message;
#endif
    return false;
}

bool Commands::handleWmMessage(const crsf_header_t *message)
{
    if (message->type != CRSF_FRAMETYPE_COMMAND || message->frame_size < 6) return false;
    const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
    if (ext->payload[0] == CRSF_COMMAND_CC)
    {
        msw.decode(ext->payload, message->frame_size - 4);
        return true;
    }
    if (ext->payload[0] == CRSF_COMMAND_SWITCH)
    {
        decodeSwitch(msw, message);
#ifdef HAS_WM_MULTISWITCH
        WmMultiSwitch::receive(message);
#endif
        return true;
    }
    return false;
}
}
#endif
