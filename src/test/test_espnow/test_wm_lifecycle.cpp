#define WMEXTENSION 1
#define WMESPNOW 1
#define TARGET_RX 1

#include "unity.h"
#include "targets.h"

// options.h uses the TX fixture layout for UNIT_TEST; it is not used by these hooks.
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
void options_SetEspNowDeviceName(const char *base);

#include "../../src/wm_rx_lifecycle.cpp"

#include <cstring>

namespace
{
bool radioModeResult;
bool connectorEnabled;
unsigned radioModeCalls;
unsigned nameCalls;
unsigned commits;
const char *selectedName;
CRSFConnector *registeredConnector;
}

bool InBindingMode;
connectionState_e connectionState;
EspNowConnector espNow;
device_t ESPNOW_device{};

RxConfig::RxConfig() : m_espNowSettings{} {}
void RxConfig::SetUID(uint8_t *) {}
bool RxConfig::SetEspNowName(const char *name)
{
    std::strncpy(m_espNowSettings.name, name, sizeof(m_espNowSettings.name) - 1);
    m_espNowSettings.name[sizeof(m_espNowSettings.name) - 1] = '\0';
    return true;
}
void RxConfig::CommitEspNow() { ++commits; }
void options_SetEspNowDeviceName(const char *name)
{
    ++nameCalls;
    selectedName = name;
}
bool EspNowConnector::selectRadioMode()
{
    ++radioModeCalls;
    return radioModeResult;
}
bool EspNowConnector::enabled() { return connectorEnabled; }
void EspNowConnector::forwardMessage(const crsf_header_t *) {}
void CRSFRouter::addConnector(CRSFConnector *connector) { registeredConnector = connector; }

void wmLifecycleSelectsRadioAndAppliesSavedName()
{
    RxConfig config;
    radioModeCalls = 0;
    radioModeResult = false;
    TEST_ASSERT_FALSE(WmRx::selectRadioMode());
    radioModeResult = true;
    TEST_ASSERT_TRUE(WmRx::selectRadioMode());
    TEST_ASSERT_EQUAL_UINT(2, radioModeCalls);

    nameCalls = 0;
    TEST_ASSERT_FALSE(WmRx::configLoaded(config));
    TEST_ASSERT_EQUAL_UINT(0, nameCalls);
    config.SetEspNowName("receiver");
    TEST_ASSERT_FALSE(WmRx::configLoaded(config));
    TEST_ASSERT_EQUAL_UINT(1, nameCalls);
    TEST_ASSERT_EQUAL_STRING("receiver", selectedName);
}

void wmLifecycleRegistersEnabledConnectorAndKeepsDeviceFirst()
{
    device_affinity_t devices[] = {WM_RX_DEVICE_ENTRIES {nullptr, 1}};
    TEST_ASSERT_EQUAL_PTR(&ESPNOW_device, devices[0].device);
    TEST_ASSERT_EQUAL_INT(1, devices[0].core);
    TEST_ASSERT_NULL(devices[1].device);

    CRSFRouter router;
    registeredConnector = nullptr;
    connectorEnabled = false;
    WmRx::registerConnectors(router);
    TEST_ASSERT_NULL(registeredConnector);
    connectorEnabled = true;
    WmRx::registerConnectors(router);
    TEST_ASSERT_EQUAL_PTR(&espNow, registeredConnector);
}

void wmLifecycleCommitsOnlyOutsideBindingAndExcludedStates()
{
    RxConfig config;
    commits = 0;
    InBindingMode = false;
    connectionState = disconnected;
    WmRx::commitPending(config);
    TEST_ASSERT_EQUAL_UINT(1, commits);
    InBindingMode = true;
    WmRx::commitPending(config);
    TEST_ASSERT_EQUAL_UINT(1, commits);
    InBindingMode = false;
    connectionState = wifiUpdate;
    WmRx::commitPending(config);
    TEST_ASSERT_EQUAL_UINT(1, commits);
}
