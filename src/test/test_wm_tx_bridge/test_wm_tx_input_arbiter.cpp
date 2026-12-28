#include <unity.h>

#include "WmTxInputArbiter.h"
#include "WmTxBridgeLed.h"
#include "WmDeviceName.h"
#include "WmTxRadioMode.h"

using WmTxBridge::Input;
using WmTxBridge::InputArbiter;

void analogArmingRequiresFreshSerialStatus();
void analogArmingHandlesClockWrapAndStaleStatus();
void wmTxLifecycleSelectsModeAndDevices();
void wmTxLifecycleUpdatesArmingOnlyOnChanges();
void wmTxLifecycleConfiguresOnlyBridgeSerial();
void wmTxLifecycleStartsReadyInputOnce();

void setUp() {}
void tearDown() {}

static void bridgeLedShowsLinkAndWifiIndependently()
{
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(false, false, 0));
    TEST_ASSERT_FALSE(WmTxBridge::ledOn(false, false, 500));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(false, false, 1000));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(false, true, 500));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(true, true, 0));
    TEST_ASSERT_FALSE(WmTxBridge::ledOn(true, true, 100));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(true, false, 200));
}

static void bridgeAndSlaveNamesPreserveSuffixAndUtf8()
{
    char name[17] = "C3";
    WmDeviceName::setWithSuffix(name, name, " Bridge");
    TEST_ASSERT_EQUAL_STRING("C3 Bridge", name);

    WmDeviceName::setWithSuffix(name, "1234567890123456", " Bridge");
    TEST_ASSERT_EQUAL_STRING("123456789 Bridge", name);
    WmDeviceName::setWithSuffix(name, "12345678\xc3\xa4Z", " Bridge");
    TEST_ASSERT_EQUAL_STRING("12345678 Bridge", name);

    WmDeviceName::setWithSuffix(name, "1234567890123456", " Slave");
    TEST_ASSERT_EQUAL_STRING("1234567890 Slave", name);
}

static void serialPreemptsAndBridgeWaitsForTimeout()
{
    InputArbiter arbiter;
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::None), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 10));
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, 11));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 110));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::Serial), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 111));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::EspNow), static_cast<int>(arbiter.active()));
}

static void serialTrafficExtendsPriorityAcrossClockWrap()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, UINT32_MAX - 30));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 10));
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, 20));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 119));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 120));
}

static void disconnectionsReleaseOnlyTheAffectedInput()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, 0));
    arbiter.disconnected(Input::EspNow);
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 1));
    arbiter.disconnected(Input::Serial);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::None), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 2));
    arbiter.disconnected(Input::EspNow);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::None), static_cast<int>(arbiter.active()));
}

static void analogSerialChannelsDoNotBlockWirelessConfiguration()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 0));
    TEST_ASSERT_FALSE(arbiter.acceptSerial(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, true, 1));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::EspNow), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.acceptSerial(CRSF_FRAMETYPE_PARAMETER_READ, true, 2));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 101));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 102));
    TEST_ASSERT_TRUE(arbiter.acceptSerial(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, false, 103));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::Serial), static_cast<int>(arbiter.active()));
}

static void serialConfigurationDoesNotInterruptSelectedWirelessChannels()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, true, 0));
    TEST_ASSERT_TRUE(arbiter.acceptSerial(CRSF_FRAMETYPE_PARAMETER_WRITE, true, 1));
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, true, 2));
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, true, 3));
#endif
    TEST_ASSERT_FALSE(arbiter.acceptWireless(CRSF_FRAMETYPE_PARAMETER_READ, true, 4));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::Serial), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_PARAMETER_READ, true, 101));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::EspNow), static_cast<int>(arbiter.active()));
}

static void radioModeFollowsPinConfiguration()
{
    using WmTxBridge::classifyRadioMode;
    using WmTxBridge::RadioMode;
    const std::array<int, 5> absent{{-1, -1, -1, -1, -1}};
    const std::array<int, 5> radio{{1, 2, 3, 4, 5}};
    const std::array<int, 5> partial{{1, 2, 3, -1, 5}};
    const std::array<int, 2> noSecond{{-1, -1}};
    const std::array<int, 2> partialSecond{{6, -1}};
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Bridge), static_cast<int>(classifyRadioMode(true, absent, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(false, absent, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Transmitter), static_cast<int>(classifyRadioMode(true, radio, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Transmitter), static_cast<int>(classifyRadioMode(false, radio, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, partial, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(false, partial, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, absent, noSecond, {7})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, radio, partialSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, radio, noSecond, {-2})));
}

static void analogStartupLocksTheSelectedSource()
{
    using WmTxBridge::StartupSelection;
    using WmTxBridge::StartupSource;
    StartupSelection selection;
    selection.begin(true, UINT32_MAX - 1000);
    TEST_ASSERT_FALSE(selection.acceptWireless(1999));
    selection.expire(1999);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(StartupSource::StoppingWifi), static_cast<int>(selection.source.load()));
    TEST_ASSERT_FALSE(selection.acceptWireless(2000));
    selection.wifiStopped();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(StartupSource::Analog), static_cast<int>(selection.source.load()));
    TEST_ASSERT_FALSE(selection.acceptWireless(2001));

    selection.begin(true, 100);
    TEST_ASSERT_TRUE(selection.acceptWireless(3099));
    selection.expire(3100);
    selection.wifiStopped();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(StartupSource::Wireless), static_cast<int>(selection.source.load()));
    TEST_ASSERT_TRUE(selection.acceptWireless(5000));
}

static void rfReadinessTracksTheSelectedInput()
{
    WmTxBridge::StartupSelection selection;
    std::atomic<bool> analogReady{false};
    std::atomic<uint32_t> wirelessRcMicros{0};
    TEST_ASSERT_TRUE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.begin(true, 0);
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.expire(3000);
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.wifiStopped();
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    analogReady.store(true);
    TEST_ASSERT_TRUE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.begin(true, 4000);
    TEST_ASSERT_TRUE(selection.acceptWireless(4001));
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    wirelessRcMicros.store(4001000);
    TEST_ASSERT_TRUE(selection.readyForRf(analogReady, wirelessRcMicros));
    wirelessRcMicros.store(0);
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
}

static void expiredWirelessChannelsStayInvalidAcrossClockWrap()
{
    std::atomic<uint32_t> last{UINT32_MAX - 100};
    WmTxBridge::expireWirelessRc(last, 999899);
    TEST_ASSERT_NOT_EQUAL(0, last.load());
    WmTxBridge::expireWirelessRc(last, 999900);
    TEST_ASSERT_EQUAL_UINT32(0, last.load());
    WmTxBridge::expireWirelessRc(last, UINT32_MAX - 100);
    TEST_ASSERT_EQUAL_UINT32(0, last.load());
}


int main()
{
    UNITY_BEGIN();
    RUN_TEST(serialPreemptsAndBridgeWaitsForTimeout);
    RUN_TEST(bridgeLedShowsLinkAndWifiIndependently);
    RUN_TEST(bridgeAndSlaveNamesPreserveSuffixAndUtf8);
    RUN_TEST(serialTrafficExtendsPriorityAcrossClockWrap);
    RUN_TEST(disconnectionsReleaseOnlyTheAffectedInput);
    RUN_TEST(analogArmingRequiresFreshSerialStatus);
    RUN_TEST(analogArmingHandlesClockWrapAndStaleStatus);
    RUN_TEST(wmTxLifecycleSelectsModeAndDevices);
    RUN_TEST(wmTxLifecycleUpdatesArmingOnlyOnChanges);
    RUN_TEST(wmTxLifecycleConfiguresOnlyBridgeSerial);
    RUN_TEST(wmTxLifecycleStartsReadyInputOnce);
    RUN_TEST(analogSerialChannelsDoNotBlockWirelessConfiguration);
    RUN_TEST(serialConfigurationDoesNotInterruptSelectedWirelessChannels);
    RUN_TEST(radioModeFollowsPinConfiguration);
    RUN_TEST(analogStartupLocksTheSelectedSource);
    RUN_TEST(rfReadinessTracksTheSelectedInput);
    RUN_TEST(expiredWirelessChannelsStayInvalidAcrossClockWrap);
    return UNITY_END();
}
