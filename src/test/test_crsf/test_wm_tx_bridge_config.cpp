#define TARGET_TX 1
#define WMEXTENSION 1
#define WMESPNOW 1

#include "config.h"
#include <unity.h>
#include <array>

namespace
{
std::array<uint8_t, RESERVED_EEPROM_SIZE> eepromBytes;
unsigned writes;
unsigned commits;
bool commitSucceeds;
}

uint8_t ELRS_EEPROM::ReadByte(uint32_t address) { return eepromBytes.at(address); }
void ELRS_EEPROM::WriteByte(uint32_t address, uint8_t value) { eepromBytes.at(address) = value; ++writes; }
bool ELRS_EEPROM::Commit() { ++commits; return commitSucceeds; }

class BridgeConfigFixture
{
public:
    uint8_t GetBridgeEspNowPower();
    bool SetBridgeEspNowPower(uint8_t power);
    ELRS_EEPROM m_eeprom;
};

#define TxConfig BridgeConfigFixture
#include "../../lib/CONFIG/WmTxBridgeConfig.cpp"
#undef TxConfig

void test_bridge_power_persists_in_eeprom()
{
    eepromBytes.fill(0xff);
    writes = commits = 0;
    commitSucceeds = true;
    BridgeConfigFixture config;
    TEST_ASSERT_EQUAL_UINT8(WmTxBridgeSettings::DefaultTxDbm, config.GetBridgeEspNowPower());
    TEST_ASSERT_FALSE(config.SetBridgeEspNowPower(1));
    TEST_ASSERT_FALSE(config.SetBridgeEspNowPower(21));
    TEST_ASSERT_EQUAL_UINT(0, writes);
    TEST_ASSERT_TRUE(config.SetBridgeEspNowPower(17));
    TEST_ASSERT_EQUAL_UINT(1, commits);
    BridgeConfigFixture reloaded;
    TEST_ASSERT_EQUAL_UINT8(17, reloaded.GetBridgeEspNowPower());
    TEST_ASSERT_TRUE(reloaded.SetBridgeEspNowPower(17));
    TEST_ASSERT_EQUAL_UINT(2, commits);
    eepromBytes[BridgeSettingsOffset + offsetof(BridgeSettingsRecord, power)] = 21;
    TEST_ASSERT_EQUAL_UINT8(WmTxBridgeSettings::DefaultTxDbm, reloaded.GetBridgeEspNowPower());
    TEST_ASSERT_TRUE(reloaded.SetBridgeEspNowPower(2));
    TEST_ASSERT_EQUAL_UINT8(2, config.GetBridgeEspNowPower());
    TEST_ASSERT_EQUAL_UINT(3, commits);
    commitSucceeds = false;
    TEST_ASSERT_FALSE(reloaded.SetBridgeEspNowPower(20));
    TEST_ASSERT_EQUAL_UINT8(2, reloaded.GetBridgeEspNowPower());
    commitSucceeds = true;
    TEST_ASSERT_TRUE(reloaded.SetBridgeEspNowPower(20));
    TEST_ASSERT_EQUAL_UINT(5, commits);
}
