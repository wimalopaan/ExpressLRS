#define TARGET_RX 1
#define WMEXTENSION 1
#define WMESPNOW 1
#define WMESPNOW_SLAVE 1
#define WMMULTISWITCH 1
#define HAS_WM_MULTISWITCH 1

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include "device.h"
#include "WmMultiSwitchDevice.h"
#include <unity.h>
#include <algorithm>
#include <array>
#include <cstring>

namespace
{
std::array<uint8_t, RESERVED_EEPROM_SIZE> eepromBytes;
unsigned reads, writes, commits, multiLoads, multiResets, multiSaves, transportSelections;
unsigned readsAtMultiLoad, writesAtMultiReset;
}

uint8_t ELRS_EEPROM::ReadByte(uint32_t address)
{
    ++reads;
    return eepromBytes.at(address);
}
void ELRS_EEPROM::WriteByte(uint32_t address, uint8_t value)
{
    ++writes;
    eepromBytes.at(address) = value;
}
bool ELRS_EEPROM::Commit() { ++commits; return true; }

namespace WmMultiSwitch
{
void load(ELRS_EEPROM &) { ++multiLoads; readsAtMultiLoad = reads; }
void save(ELRS_EEPROM &) { ++multiSaves; }
void resetStorage(ELRS_EEPROM &) { ++multiResets; writesAtMultiReset = writes; }
void selectTransport(ELRS_EEPROM &) { ++transportSelections; }
}

class WmConfigFixture
{
public:
    rx_config_t m_config{};
    EspNowSettings m_espNowSettings{};
    bool m_espNowModified = false;
    ELRS_EEPROM *m_eeprom;
    uint32_t m_modified = 0;
    unsigned configCommits = 0;
    unsigned uidChecks = 0;
    uint32_t modifiedAtCommit = 0;
    bool uidSkip = true;
    bool commitBeforeUid = false;

    explicit WmConfigFixture(ELRS_EEPROM &eeprom) : m_eeprom(&eeprom) {}
    void loadWmExtensions();
    void resetWmExtensions(bool factoryReset);
    bool upgradeWmV11(uint32_t version);
    void CommitMultiswitch();
    void SelectMultiswitchTransport();
    void SetEspNowChannel(uint8_t channel);
    void SetEspNowPower(uint8_t power);
    bool SetEspNowName(const char *name);
    void CommitEspNow();
    uint32_t Commit() { ++configCommits; modifiedAtCommit = m_modified; m_modified = 0; return modifiedAtCommit; }
    void CheckUpdateFlashedUid(bool skip) { ++uidChecks; uidSkip = skip; commitBeforeUid = configCommits != 0; }
};

#define RxConfig WmConfigFixture
#define HAS_SERIAL3 1
#define PROTOCOL_SERIAL1_SCORPION_TLM 12
#define PROTOCOL_SERIAL1_OFF 0
#include "../../lib/CONFIG/WmRxConfig.cpp"
#undef RxConfig

static void resetStorage()
{
    eepromBytes.fill(0xff);
    reads = writes = commits = multiLoads = multiResets = multiSaves = transportSelections = 0;
    readsAtMultiLoad = writesAtMultiReset = 0;
}

void wmConfigLoadsAndValidatesEspNowRecord()
{
    resetStorage();
    ELRS_EEPROM eeprom;
    WmConfigFixture config(eeprom);
    const uint8_t record[] = {0x01, 0x4e, 0x53, 0x45, 7, 10, 'P', 'l', 'a', 'n', 'e', 0};
    std::copy(record, record + sizeof(record), eepromBytes.begin() + 256);
    std::fill(eepromBytes.begin() + 256 + sizeof(record), eepromBytes.begin() + 256 + sizeof(EspNowRecord), 0);
    config.m_espNowModified = true;
    config.loadWmExtensions();
    TEST_ASSERT_EQUAL_UINT8(7, config.m_espNowSettings.channel);
    TEST_ASSERT_EQUAL_UINT8(10, config.m_espNowSettings.power);
    TEST_ASSERT_EQUAL_STRING("Plane", config.m_espNowSettings.name);
    TEST_ASSERT_FALSE(config.m_espNowModified);
    TEST_ASSERT_EQUAL_UINT(sizeof(EspNowRecord), reads);
    TEST_ASSERT_EQUAL_UINT(reads, readsAtMultiLoad);
    TEST_ASSERT_EQUAL_UINT(1, multiLoads);
    TEST_ASSERT_EQUAL_UINT(0, writes);

    eepromBytes[260] = 14;
    config.loadWmExtensions();
    TEST_ASSERT_EQUAL_UINT8(0, config.m_espNowSettings.channel);
    TEST_ASSERT_EQUAL_STRING("", config.m_espNowSettings.name);
    eepromBytes[260] = 7;
    eepromBytes[261] = 21;
    config.loadWmExtensions();
    TEST_ASSERT_EQUAL_UINT8(0, config.m_espNowSettings.power);
    eepromBytes[261] = 10;
    eepromBytes[262] = 1;
    config.loadWmExtensions();
    TEST_ASSERT_EQUAL_STRING("", config.m_espNowSettings.name);
    std::fill(eepromBytes.begin() + 262, eepromBytes.begin() + 279, 'A');
    config.loadWmExtensions();
    TEST_ASSERT_EQUAL_STRING("", config.m_espNowSettings.name);
    eepromBytes[256] = 0;
    config.loadWmExtensions();
    TEST_ASSERT_EQUAL_UINT8(0, config.m_espNowSettings.channel);
    TEST_ASSERT_EQUAL_UINT(6, multiLoads);
}

void wmConfigWritesAndResetsOnlyExpectedStorage()
{
    resetStorage();
    ELRS_EEPROM eeprom;
    WmConfigFixture config(eeprom);
    config.SetEspNowChannel(14);
    config.SetEspNowPower(1);
    TEST_ASSERT_FALSE(config.SetEspNowName("   "));
    TEST_ASSERT_FALSE(config.SetEspNowName("\x7f"));
    TEST_ASSERT_FALSE(config.SetEspNowName("0123456789abcdefg"));
    TEST_ASSERT_FALSE(config.m_espNowModified);
    config.CommitEspNow();
    TEST_ASSERT_EQUAL_UINT(0, commits);
    TEST_ASSERT_EQUAL_UINT(0, writes);

    config.SetEspNowChannel(9);
    config.SetEspNowPower(15);
    TEST_ASSERT_TRUE(config.SetEspNowName("Test"));
    TEST_ASSERT_TRUE(config.m_espNowModified);
    config.CommitEspNow();
    const uint8_t expected[] = {0x01, 0x4e, 0x53, 0x45, 9, 15, 'T', 'e', 's', 't', 0,
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, eepromBytes.data() + 256, sizeof(expected));
    TEST_ASSERT_EQUAL_UINT8(0xff, eepromBytes[255]);
    TEST_ASSERT_EQUAL_UINT8(0xff, eepromBytes[256 + sizeof(EspNowRecord)]);
    TEST_ASSERT_EQUAL_UINT(sizeof(EspNowRecord), writes);
    TEST_ASSERT_EQUAL_UINT(1, commits);
    TEST_ASSERT_FALSE(config.m_espNowModified);
    config.CommitEspNow();
    TEST_ASSERT_EQUAL_UINT(1, commits);

    config.SetEspNowPower(15);
    TEST_ASSERT_TRUE(config.SetEspNowName("Test"));
    TEST_ASSERT_FALSE(config.m_espNowModified);
    config.SetEspNowChannel(10);
    TEST_ASSERT_TRUE(config.m_espNowModified);
    config.resetWmExtensions(false);
    TEST_ASSERT_EQUAL_UINT8(0x01, eepromBytes[256]);
    TEST_ASSERT_EQUAL_UINT8(10, config.m_espNowSettings.channel);
    TEST_ASSERT_TRUE(config.m_espNowModified);
    TEST_ASSERT_EQUAL_UINT(1, multiResets);
    TEST_ASSERT_EQUAL_UINT(sizeof(EspNowRecord), writesAtMultiReset);
    config.resetWmExtensions(true);
    TEST_ASSERT_EQUAL_UINT8(0, eepromBytes[256]);
    TEST_ASSERT_EQUAL_UINT8(0, config.m_espNowSettings.channel);
    TEST_ASSERT_EQUAL_STRING("", config.m_espNowSettings.name);
    TEST_ASSERT_FALSE(config.m_espNowModified);
    TEST_ASSERT_EQUAL_UINT(2, multiResets);
    TEST_ASSERT_EQUAL_UINT(sizeof(EspNowRecord) + 1, writesAtMultiReset);
    TEST_ASSERT_EQUAL_UINT(1, commits);
    config.CommitMultiswitch();
    config.SelectMultiswitchTransport();
    TEST_ASSERT_EQUAL_UINT(1, multiSaves);
    TEST_ASSERT_EQUAL_UINT(1, transportSelections);
    TEST_ASSERT_TRUE(config.SetEspNowName("0123456789abcdef"));
}

void wmConfigMigratesV11WithoutChangingOtherBits()
{
    resetStorage();
    ELRS_EEPROM eeprom;
    WmConfigFixture config(eeprom);
    const uint32_t original[] = {
        0x00a33b21, 0x01a14321, 0x02a27b21, 0x03a91321
    };
    for (unsigned i = 0; i < 4; ++i)
        config.m_config.pwmChannels[i].raw = original[i];
    config.m_config.serial2Protocol = 12;
    config.m_modified = 42;
    TEST_ASSERT_FALSE(config.upgradeWmV11(10));
    TEST_ASSERT_EQUAL_UINT(0, config.configCommits);
    TEST_ASSERT_EQUAL_HEX32(original[1], config.m_config.pwmChannels[1].raw);

    TEST_ASSERT_TRUE(config.upgradeWmV11(11));
    TEST_ASSERT_EQUAL_HEX32(original[0], config.m_config.pwmChannels[0].raw);
    for (unsigned i = 1; i < 4; ++i)
    {
        const uint32_t expected = (original[i] & ~((0x0fU << 16) | (3U << 24))) | (uint32_t(somPwm) << 16);
        TEST_ASSERT_EQUAL_HEX32(expected, config.m_config.pwmChannels[i].raw);
        TEST_ASSERT_EQUAL_UINT8(somPwm, config.m_config.pwmChannels[i].getMode());
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(15, uint32_t(config.m_config.pwmChannels[i].val.inputChannel));
    }
    TEST_ASSERT_EQUAL_UINT8(0, config.m_config.serial2Protocol);
    TEST_ASSERT_EQUAL_HEX32(RX_CONFIG_VERSION | RX_CONFIG_MAGIC, config.m_config.version);
    TEST_ASSERT_EQUAL_HEX32(EVENT_CONFIG_MODEL_CHANGED, config.modifiedAtCommit);
    TEST_ASSERT_EQUAL_UINT(1, config.configCommits);
    TEST_ASSERT_EQUAL_UINT(1, config.uidChecks);
    TEST_ASSERT_FALSE(config.uidSkip);
    TEST_ASSERT_TRUE(config.commitBeforeUid);
}
