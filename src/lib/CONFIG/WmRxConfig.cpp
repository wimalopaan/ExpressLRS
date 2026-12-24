#if defined(TARGET_RX)

#include "config.h"
#include "device.h"
#include "logging.h"

#if defined(WMEXTENSION) && defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

#if defined(WMEXTENSION) && defined(WMESPNOW)
namespace
{
constexpr unsigned EspNowStorageOffset = 256;
constexpr uint32_t EspNowStorageMagic = 0x45534e01;
struct EspNowRecord
{
    uint32_t magic;
    EspNowSettings settings;
};
static_assert(sizeof(rx_config_t) <= EspNowStorageOffset, "ESP-NOW settings overlap RxConfig");
static_assert(EspNowStorageOffset + sizeof(EspNowRecord) <= 512, "ESP-NOW settings overlap Multiswitch");

bool validEspNowName(const char *name)
{
    bool nonblank = false;
    for (size_t i = 0; i <= ELRSOPTS_DEVICENAME_SIZE; ++i)
    {
        const unsigned char ch = name[i];
        if (ch == '\0')
            return i == 0 || nonblank;
        if (ch < ' ' || ch > '~')
            return false;
        nonblank |= ch != ' ';
    }
    return false;
}
}
#endif

void RxConfig::loadWmExtensions()
{
#if defined(WMEXTENSION) && defined(WMESPNOW)
    EspNowRecord record;
    m_eeprom->Get(EspNowStorageOffset, record);
    m_espNowSettings = {};
    m_espNowModified = false;
    if (record.magic == EspNowStorageMagic)
    {
        if ((record.settings.channel == 0 || (record.settings.channel >= EspNowSettings::MinChannel &&
                                              record.settings.channel <= EspNowSettings::MaxChannel)) &&
            (record.settings.power == 0 || (record.settings.power >= EspNowSettings::MinTxDbm &&
                                            record.settings.power <= EspNowSettings::MaxTxDbm)) &&
            validEspNowName(record.settings.name))
            m_espNowSettings = record.settings;
        else
            ERRLN("Invalid saved ESP-NOW settings");
    }
#endif
#ifdef HAS_WM_MULTISWITCH
    WmMultiSwitch::load(*m_eeprom);
#endif
}

void RxConfig::resetWmExtensions(bool factoryReset)
{
#if defined(WMEXTENSION) && defined(WMESPNOW)
    if (factoryReset)
    {
        m_espNowSettings = {};
        m_espNowModified = false;
        m_eeprom->WriteByte(EspNowStorageOffset, 0);
    }
#else
    (void)factoryReset;
#endif
#ifdef HAS_WM_MULTISWITCH
    WmMultiSwitch::resetStorage(*m_eeprom);
#endif
}

bool RxConfig::upgradeWmV11(uint32_t version)
{
#if defined(WMEXTENSION)
    if (version == 11)
    {
        // Stock and WM v11 use bit 24 for different fields. Do not drive an
        // ambiguous pin until its mode and input are selected again.
        for (unsigned ch = 0; ch < PWM_MAX_CHANNELS; ++ch)
        {
            rx_config_pwm_t pwm;
            pwm.raw = m_config.pwmChannels[ch].raw;
            if (pwm.raw & (3U << 24))
            {
                pwm.val.inputChannel = uint32_t(pwm.val.inputChannel) & 0x0f;
                pwm.setMode(somPwm);
                m_config.pwmChannels[ch].raw = pwm.raw;
            }
        }
#if defined(HAS_SERIAL3)
        // Legacy WM ESCape32 and upstream Scorpion both used protocol 12.
        if (m_config.serial2Protocol == PROTOCOL_SERIAL1_SCORPION_TLM)
        {
            m_config.serial2Protocol = PROTOCOL_SERIAL1_OFF;
        }
#endif
        m_config.version = RX_CONFIG_VERSION | RX_CONFIG_MAGIC;
        m_modified = EVENT_CONFIG_MODEL_CHANGED;
        Commit();
        CheckUpdateFlashedUid(false);
        return true;
    }
#else
    (void)version;
#endif
    return false;
}

#ifdef HAS_WM_MULTISWITCH
void RxConfig::CommitMultiswitch()
{
    WmMultiSwitch::save(*m_eeprom);
}
#if defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
void RxConfig::SelectMultiswitchTransport()
{
    WmMultiSwitch::selectTransport(*m_eeprom);
}
#endif
#endif

#if defined(WMEXTENSION) && defined(WMESPNOW)
void RxConfig::SetEspNowChannel(uint8_t channel)
{
    if (channel != 0 && (channel < EspNowSettings::MinChannel || channel > EspNowSettings::MaxChannel))
    {
        ERRLN("Invalid ESP-NOW channel: %u", channel);
        return;
    }
    if (m_espNowSettings.channel != channel)
    {
        m_espNowSettings.channel = channel;
        m_espNowModified = true;
    }
}

void RxConfig::SetEspNowPower(uint8_t power)
{
    if (power != 0 && (power < EspNowSettings::MinTxDbm || power > EspNowSettings::MaxTxDbm))
    {
        ERRLN("Invalid ESP-NOW TX power: %u", power);
        return;
    }
    if (m_espNowSettings.power != power)
    {
        m_espNowSettings.power = power;
        m_espNowModified = true;
    }
}

bool RxConfig::SetEspNowName(const char *name)
{
    if (!validEspNowName(name))
    {
        ERRLN("Invalid ESP-NOW device name");
        return false;
    }
    if (strcmp(m_espNowSettings.name, name) != 0)
    {
        memset(m_espNowSettings.name, 0, sizeof(m_espNowSettings.name));
        strcpy(m_espNowSettings.name, name);
        m_espNowModified = true;
    }
    return true;
}

void RxConfig::CommitEspNow()
{
    if (!m_espNowModified)
        return;
    const EspNowRecord record{EspNowStorageMagic, m_espNowSettings};
    m_eeprom->Put(EspNowStorageOffset, record);
    m_eeprom->Commit();
    m_espNowModified = false;
}
#endif
#endif
