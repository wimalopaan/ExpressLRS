#pragma once

#include "WmMultiSwitch.h"
#include "crsf_protocol.h"

namespace WmMultiSwitch
{
inline bool isUartRcFrame(const crsf_header_t *message)
{
    return message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED &&
        (message->frame_size == CRSF_FRAME_SIZE(sizeof(crsf_channels_s)) ||
         message->frame_size == CRSF_FRAME_SIZE(sizeof(crsf_channels_s) + 1));
}

inline size_t addressedSwitchPayloadSize(const Settings &settings, const crsf_header_t *message)
{
    if (message->type != CRSF_FRAMETYPE_COMMAND || message->frame_size < 6 ||
        message->frame_size > CRSF_MAX_PACKET_LEN - 2) return 0;
    const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
    if (ext->orig_addr != CRSF_ADDRESS_RADIO_TRANSMITTER || ext->payload[0] != CRSF_COMMAND_SWITCH ||
        (ext->dest_addr != CRSF_ADDRESS_BROADCAST && ext->dest_addr != CRSF_ADDRESS_CRSF_RECEIVER &&
         (ext->dest_addr < 0xc0 || ext->dest_addr > 0xcf))) return 0;

    const auto *payload = ext->payload + 1;
    const size_t size = message->frame_size - 5;
    if (Engine::addressedCommand(settings, payload, size)) return size;

    // EdgeTX adds a command CRC before the outer frame CRC.
    if (Engine::addressedCommand(settings, payload, size - 1) &&
        crsfCommandCrc(reinterpret_cast<const uint8_t *>(message) + 2, message->frame_size - 2) == payload[size - 1])
        return size - 1;
    return 0;
}
}

#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(TARGET_RX) && defined(PLATFORM_ESP32)
#define HAS_WM_MULTISWITCH

class ELRS_EEPROM;
class CRSFConnector;

namespace WmMultiSwitch
{
void load(ELRS_EEPROM &storage);
void save(ELRS_EEPROM &storage);
void resetStorage(ELRS_EEPROM &storage);
Settings getSettings();
void setSettings(const Settings &value);
void enableCommands();
void test(uint8_t index, uint8_t action);
bool isModuleFrame(const crsf_header_t *message);
bool acceptsRouterInput(const CRSFConnector *connector);
void receive(const crsf_header_t *message);
void receiveUart(const crsf_header_t *message);
bool uartConnected(uint32_t now);
#if defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
void selectTransport(ELRS_EEPROM &storage);
#endif
void update(uint32_t now, bool connected, uint8_t enabled, int statusPin);
const std::array<uint8_t, Outputs> &duties();
bool usesPwm(unsigned index);
}
#endif
