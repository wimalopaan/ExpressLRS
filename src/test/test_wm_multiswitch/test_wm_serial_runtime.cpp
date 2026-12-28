#define TARGET_RX 1
#define WMEXTENSION 1

#include <unity.h>
#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include "../../src/rx-serial/SerialESCape32.h"

enum eSerial1Protocol : uint8_t
{
    PROTOCOL_SERIAL1_OFF,
    PROTOCOL_SERIAL1_CRSF,
    PROTOCOL_SERIAL1_ESCAPE32
};

class WmRuntimeTestConfig
{
public:
    eSerial1Protocol first = PROTOCOL_SERIAL1_OFF;
    eSerial1Protocol second = PROTOCOL_SERIAL1_OFF;
    unsigned writes = 0;
    bool configEvent = false;
    eSerial1Protocol GetSerial1Protocol() const { return first; }
    eSerial1Protocol GetSerial2Protocol() const { return second; }
    void SetSerial1Protocol(eSerial1Protocol protocol, bool event)
    {
        first = protocol;
        configEvent |= event;
        ++writes;
    }
    void SetSerial2Protocol(eSerial1Protocol protocol, bool event)
    {
        second = protocol;
        configEvent |= event;
        ++writes;
    }
};

extern volatile bool reconfigureSerials;
static unsigned runtimeEvents;
static uint32_t runtimeEvent;
static void captureRuntimeEvent(uint32_t event)
{
    ++runtimeEvents;
    runtimeEvent = event;
}

#define PLATFORM_ESP32 1
#define HAS_SERIAL3 1
#define WMESCAPE32 1
#define WMESCAPE32_USE_SIMULTANEOUSLY 1
#define RxConfig WmRuntimeTestConfig
#define WmSerial WmRuntimeTest
#define devicesTriggerEvent captureRuntimeEvent
#include "../../src/rx-serial/WmSerialRuntime.cpp"

void wmSerialReconfiguresOnlyPendingCrsfPortsInWifi()
{
    WmRuntimeTestConfig config;
    config.first = PROTOCOL_SERIAL1_CRSF;
    config.second = PROTOCOL_SERIAL1_OFF;
    reconfigureSerials = true;
    runtimeEvents = 0;
    connectionState = disconnected;
    WmRuntimeTest::reconfigureWifiSerials(config);
    TEST_ASSERT_TRUE(reconfigureSerials);
    TEST_ASSERT_EQUAL_UINT(0, runtimeEvents);
    TEST_ASSERT_EQUAL_UINT(0, config.writes);

    connectionState = wifiUpdate;
    WmRuntimeTest::reconfigureWifiSerials(config);
    TEST_ASSERT_FALSE(reconfigureSerials);
    TEST_ASSERT_EQUAL(PROTOCOL_SERIAL1_ESCAPE32, config.first);
    TEST_ASSERT_EQUAL(PROTOCOL_SERIAL1_OFF, config.second);
    TEST_ASSERT_EQUAL_UINT(1, config.writes);
    TEST_ASSERT_FALSE(config.configEvent);
    TEST_ASSERT_EQUAL_UINT(1, runtimeEvents);
    TEST_ASSERT_EQUAL_UINT32(EVENT_RUNTIME_RECONFIGURE_SERIAL, runtimeEvent);
    WmRuntimeTest::reconfigureWifiSerials(config);
    TEST_ASSERT_EQUAL_UINT(1, runtimeEvents);

    config.first = PROTOCOL_SERIAL1_CRSF;
    config.second = PROTOCOL_SERIAL1_CRSF;
    reconfigureSerials = true;
    WmRuntimeTest::reconfigureWifiSerials(config);
    TEST_ASSERT_EQUAL(PROTOCOL_SERIAL1_ESCAPE32, config.first);
    TEST_ASSERT_EQUAL(PROTOCOL_SERIAL1_ESCAPE32, config.second);
    TEST_ASSERT_EQUAL_UINT(3, config.writes);
    TEST_ASSERT_FALSE(config.configEvent);
    TEST_ASSERT_EQUAL_UINT(2, runtimeEvents);

    reconfigureSerials = true;
    WmRuntimeTest::reconfigureWifiSerials(config);
    TEST_ASSERT_FALSE(reconfigureSerials);
    TEST_ASSERT_EQUAL_UINT(3, config.writes);
    TEST_ASSERT_EQUAL_UINT(3, runtimeEvents);
}
