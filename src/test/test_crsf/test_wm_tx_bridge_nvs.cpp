#define TARGET_TX 1
#define WMEXTENSION 1
#define WMESPNOW 1

#include "config.h"
#include "logging.h"
#include "WmTxBridgeSettings.h"
#include <unity.h>

namespace
{
constexpr int ESP_OK = 0;
constexpr int ESP_ERR_NVS_NOT_FOUND = 1;
constexpr int TestError = 2;
uint8_t storedPower, pendingPower;
bool stored, failRead, failWrite, failCommit;
unsigned writeCalls, commitCalls;
}

static int nvs_get_u8(int, const char *, uint8_t *value)
{
    if (failRead)
        return TestError;
    if (!stored)
        return ESP_ERR_NVS_NOT_FOUND;
    *value = storedPower;
    return ESP_OK;
}
static int nvs_set_u8(int, const char *, uint8_t value)
{
    ++writeCalls;
    if (failWrite)
        return TestError;
    pendingPower = value;
    return ESP_OK;
}
static int nvs_commit(int)
{
    ++commitCalls;
    if (failCommit)
        return TestError;
    storedPower = pendingPower;
    stored = true;
    return ESP_OK;
}

class BridgeNvsFixture
{
public:
    uint8_t GetBridgeEspNowPower();
    bool SetBridgeEspNowPower(uint8_t power);
    int handle = 0;
};

#define PLATFORM_ESP32 1
#define TxConfig BridgeNvsFixture
#include "../../lib/CONFIG/WmTxBridgeConfig.cpp"
#undef TxConfig
#undef PLATFORM_ESP32

void test_bridge_power_persists_in_nvs()
{
    stored = failRead = failWrite = failCommit = false;
    writeCalls = commitCalls = 0;
    BridgeNvsFixture config;
    TEST_ASSERT_EQUAL_UINT8(WmTxBridgeSettings::DefaultTxDbm, config.GetBridgeEspNowPower());
    TEST_ASSERT_FALSE(config.SetBridgeEspNowPower(21));
    TEST_ASSERT_EQUAL_UINT(0, writeCalls);
    TEST_ASSERT_TRUE(config.SetBridgeEspNowPower(17));
    BridgeNvsFixture reloaded;
    TEST_ASSERT_EQUAL_UINT8(17, reloaded.GetBridgeEspNowPower());
    failWrite = true;
    TEST_ASSERT_FALSE(reloaded.SetBridgeEspNowPower(18));
    TEST_ASSERT_EQUAL_UINT(1, commitCalls);
    failWrite = false;
    failCommit = true;
    TEST_ASSERT_FALSE(reloaded.SetBridgeEspNowPower(18));
    TEST_ASSERT_EQUAL_UINT8(17, reloaded.GetBridgeEspNowPower());
    failCommit = false;
    TEST_ASSERT_TRUE(reloaded.SetBridgeEspNowPower(18));
    TEST_ASSERT_EQUAL_UINT8(18, config.GetBridgeEspNowPower());
    TEST_ASSERT_EQUAL_UINT(4, writeCalls);
    TEST_ASSERT_EQUAL_UINT(3, commitCalls);
    storedPower = 21;
    TEST_ASSERT_EQUAL_UINT8(WmTxBridgeSettings::DefaultTxDbm, config.GetBridgeEspNowPower());
    failRead = true;
    TEST_ASSERT_EQUAL_UINT8(WmTxBridgeSettings::DefaultTxDbm, config.GetBridgeEspNowPower());
}
