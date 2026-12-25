#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMESPNOW)

#include "config.h"
#include "logging.h"
#include "WmTxBridgeSettings.h"

#if !defined(PLATFORM_ESP32)
namespace
{
constexpr unsigned BridgeSettingsOffset = 768;
constexpr uint32_t BridgeSettingsMagic = 0x42504f01;
struct BridgeSettingsRecord
{
    uint32_t magic;
    uint8_t power;
    uint8_t reserved[3];
};
static_assert(sizeof(tx_config_t) <= BridgeSettingsOffset, "Bridge settings overlap TxConfig");
static_assert(BridgeSettingsOffset + sizeof(BridgeSettingsRecord) <= RESERVED_EEPROM_SIZE,
              "Bridge settings exceed EEPROM");
}
#endif

uint8_t TxConfig::GetBridgeEspNowPower()
{
    uint8_t power = 0;
#if defined(PLATFORM_ESP32)
    const auto result = nvs_get_u8(handle, "bridge_tx_dbm", &power);
    if (result == ESP_ERR_NVS_NOT_FOUND)
        return WmTxBridgeSettings::DefaultTxDbm;
    if (result != ESP_OK)
    {
        ERRLN("Bridge TX power read failed: %d", result);
        return WmTxBridgeSettings::DefaultTxDbm;
    }
#else
    BridgeSettingsRecord record;
    m_eeprom.Get(BridgeSettingsOffset, record);
    if (record.magic != BridgeSettingsMagic)
        return WmTxBridgeSettings::DefaultTxDbm;
    power = record.power;
#endif
    if (!WmTxBridgeSettings::validPower(power))
    {
        ERRLN("Invalid saved bridge TX power: %u", power);
        return WmTxBridgeSettings::DefaultTxDbm;
    }
    return power;
}

bool TxConfig::SetBridgeEspNowPower(uint8_t power)
{
    if (!WmTxBridgeSettings::validPower(power))
    {
        ERRLN("Invalid bridge TX power: %u", power);
        return false;
    }
#if defined(PLATFORM_ESP32)
    const auto result = nvs_set_u8(handle, "bridge_tx_dbm", power);
    if (result != ESP_OK)
    {
        ERRLN("Bridge TX power write failed: %d", result);
        return false;
    }
    const auto commitResult = nvs_commit(handle);
    if (commitResult != ESP_OK)
    {
        ERRLN("Bridge TX power commit failed: %d", commitResult);
        return false;
    }
#else
    BridgeSettingsRecord previous;
    m_eeprom.Get(BridgeSettingsOffset, previous);
    const BridgeSettingsRecord record{BridgeSettingsMagic, power, {}};
    m_eeprom.Put(BridgeSettingsOffset, record);
    if (!m_eeprom.Commit())
    {
        m_eeprom.Put(BridgeSettingsOffset, previous);
        return false;
    }
#endif
    return true;
}
#endif
