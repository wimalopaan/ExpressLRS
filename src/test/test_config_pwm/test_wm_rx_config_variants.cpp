#define TARGET_RX 1
#define WMEXTENSION 1
#undef WMESPNOW
#undef WMMULTISWITCH
#undef HAS_WM_MULTISWITCH

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include <unity.h>

class NoSerial3Config
{
public:
    rx_config_t m_config{};
    uint32_t m_modified = 0;
    unsigned commits = 0;
    unsigned uidChecks = 0;
    void loadWmExtensions();
    void resetWmExtensions(bool factoryReset);
    bool upgradeWmV11(uint32_t version);
    uint32_t Commit() { ++commits; return m_modified; }
    void CheckUpdateFlashedUid(bool) { ++uidChecks; }
};

#define RxConfig NoSerial3Config
#include "../../lib/CONFIG/WmRxConfig.cpp"
#undef RxConfig
#undef WMEXTENSION

class StandardConfig
{
public:
    void loadWmExtensions();
    void resetWmExtensions(bool factoryReset);
    bool upgradeWmV11(uint32_t version);
};

#define RxConfig StandardConfig
#include "../../lib/CONFIG/WmRxConfig.cpp"
#undef RxConfig

void wmConfigKeepsSerial3FieldWithoutSerial3Support()
{
    NoSerial3Config config;
    config.m_config.serial2Protocol = 12;
    config.m_config.pwmChannels[0].raw = 1U << 24;
    TEST_ASSERT_TRUE(config.upgradeWmV11(11));
    TEST_ASSERT_EQUAL_UINT8(12, config.m_config.serial2Protocol);
    TEST_ASSERT_EQUAL_UINT8(somPwm, config.m_config.pwmChannels[0].getMode());
    TEST_ASSERT_EQUAL_UINT(1, config.commits);
    TEST_ASSERT_EQUAL_UINT(1, config.uidChecks);
}

void standardConfigDoesNotApplyWmMigration()
{
    StandardConfig config;
    config.loadWmExtensions();
    config.resetWmExtensions(true);
    config.resetWmExtensions(false);
    TEST_ASSERT_FALSE(config.upgradeWmV11(11));
}
