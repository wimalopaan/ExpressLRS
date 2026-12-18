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

inline bool isUartSwitchCommand(const Settings &settings, const crsf_header_t *message)
{
    if (message->type != CRSF_FRAMETYPE_COMMAND || message->frame_size < 6 ||
        message->frame_size > CRSF_MAX_PACKET_LEN - 2) return false;
    const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
    return ext->orig_addr == CRSF_ADDRESS_RADIO_TRANSMITTER &&
        (ext->dest_addr == CRSF_ADDRESS_CRSF_RECEIVER || (ext->dest_addr >= 0xc0 && ext->dest_addr <= 0xcf)) &&
        ext->payload[0] == CRSF_COMMAND_SWITCH &&
        Engine::addressedCommand(settings, ext->payload + 1, message->frame_size - 5);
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
