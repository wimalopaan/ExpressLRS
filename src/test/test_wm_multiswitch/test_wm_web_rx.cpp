#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#undef WMESPNOW

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include "WmMultiSwitchDevice.h"
#include "RxRadioMode.h"
#include "../../src/rx_espnow.h"
#include "../../src/rx-serial/SerialESCape32.h"
#include <unity.h>

namespace
{
bool espNowEnabled, espNowStopped;
}

class EspNowConnector
{
public:
    static bool enabled() { return espNowEnabled; }
    bool stopped() const { return espNowStopped; }
};

EspNowConnector espNow;
bool isArmed = false;
volatile bool reconfigureSerials = false;

#define PLATFORM_ESP32 1
#define HAS_WM_MULTISWITCH 1
#define WMESPNOW 1
#define WMESCAPE32 1
#define WMESCAPE32_USE_SIMULTANEOUSLY 1
#define GPIO_PIN_BUTTON 5
#define WmWeb WmWebRxTest
#include "../../lib/WIFI/WmWeb.cpp"

void wmWebPreservesWifiSafetyAndPwmFeatures()
{
    using namespace WmWebRxTest;
    rxRadioMode = RxRadioMode::Ota;
    espNowEnabled = false;
    isArmed = false;
    TEST_ASSERT_EQUAL(LinkActiveAction::Continue, linkActiveAction());
    isArmed = true;
    TEST_ASSERT_EQUAL(LinkActiveAction::Continue, linkActiveAction());
    espNowEnabled = true;
    isArmed = false;
    TEST_ASSERT_EQUAL(LinkActiveAction::StopRadio, linkActiveAction());
    isArmed = true;
    TEST_ASSERT_EQUAL(LinkActiveAction::Reject, linkActiveAction());
    rxRadioMode = RxRadioMode::MultiswitchUart;
    TEST_ASSERT_EQUAL(LinkActiveAction::StopRadio, linkActiveAction());

    espNowStopped = false;
    TEST_ASSERT_TRUE(waitForEspNow());
    espNowStopped = true;
    TEST_ASSERT_FALSE(waitForEspNow());
    connectionState = disconnected;
    TEST_ASSERT_FALSE(retryWifiEvent());
    connectionState = wifiUpdate;
    TEST_ASSERT_TRUE(retryWifiEvent());
    connectionState = FAILURE_STATES;
    TEST_ASSERT_FALSE(retryWifiEvent());
    connectionState = radioFailed;
    TEST_ASSERT_TRUE(retryWifiEvent());

    TEST_ASSERT_EQUAL_UINT16(1536, pwmFeatures(0, 4));
    TEST_ASSERT_EQUAL_UINT16(512, pwmFeatures(0, GPIO_PIN_BUTTON));
    TEST_ASSERT_EQUAL_UINT16(0, pwmFeatures(0, 6));
    TEST_ASSERT_EQUAL_UINT16(0, pwmFeatures(0, UNDEF_PIN));
    TEST_ASSERT_EQUAL_UINT16(1024, pwmFeatures(8, 4));

    reconfigureSerials = false;
    radioStopped();
    TEST_ASSERT_TRUE(reconfigureSerials);
}
