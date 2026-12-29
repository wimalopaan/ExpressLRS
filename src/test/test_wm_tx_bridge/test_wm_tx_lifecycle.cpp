#define TARGET_TX 1
#define WMEXTENSION 1
#define WMESPNOW 1
#define WMRXTX_ANALOG 1

#include <unity.h>
#include "targets.h"

class TestLifecycleSerial : public HardwareSerial
{
public:
    int baud = 0;
    unsigned long timeout = 1;
    void begin(int value) { baud = value; }
    void setTimeout(unsigned long value) { timeout = value; }
};
static TestLifecycleSerial lifecycleSerial;
#define Serial lifecycleSerial
#define WmAnalogArming WmLifecycleTestArming
#include "../../src/wm_tx_lifecycle.cpp"
#undef WmAnalogArming
#undef Serial

namespace
{
bool validMode;
bool bridgeMode;
device_affinity_t *registeredDevices;
uint8_t registeredCount;
uint32_t lastEvent;
unsigned events;
bool localConfigured = true;
unsigned fallbackCalls;
}

namespace WmAnalog
{
bool configured() { return localConfigured; }
std::atomic<bool> readyFlag{false};
void applyRemoteFallback(uint8_t) { ++fallbackCalls; }
}

bool isArmed;
connectionState_e connectionState;
device_t TX_ESPNOW_device{}, LED_device{}, RGB_device{}, WIFI_device{}, Button_device{};

namespace WmTxEspNow
{
WmTxBridge::StartupSelection startup;
std::atomic<bool> analogReady{false};
std::atomic<uint32_t> wirelessRcMicros{0};
bool selectRadioMode() { return validMode; }
bool bridgeMode() { return ::bridgeMode; }
}

void devicesRegister(device_affinity_t *devices, uint8_t count)
{
    registeredDevices = devices;
    registeredCount = count;
}

void devicesTriggerEvent(uint32_t event)
{
    lastEvent = event;
    ++events;
}

void wmTxLifecycleSelectsModeAndDevices()
{
    WmTxLifecycle::initializeArming();
    validMode = true;
    bridgeMode = false;
    isArmed = false;
    TEST_ASSERT_TRUE(WmTxLifecycle::selectMode());
    TEST_ASSERT_FALSE(WmTxLifecycle::standalone());
    TEST_ASSERT_TRUE(isArmed);

    bridgeMode = true;
    isArmed = false;
    TEST_ASSERT_TRUE(WmTxLifecycle::selectMode());
    TEST_ASSERT_TRUE(WmTxLifecycle::standalone());
    TEST_ASSERT_FALSE(isArmed);
    WmTxLifecycle::registerStandaloneDevices(true);
    TEST_ASSERT_EQUAL_UINT(5, registeredCount);
    TEST_ASSERT_EQUAL_PTR(&TX_ESPNOW_device, registeredDevices[0].device);
    TEST_ASSERT_EQUAL_PTR(&WIFI_device, registeredDevices[3].device);

    validMode = false;
    bridgeMode = false;
    TEST_ASSERT_FALSE(WmTxLifecycle::selectMode());
    TEST_ASSERT_TRUE(WmTxLifecycle::standalone());
    WmTxLifecycle::registerStandaloneDevices(false);
    TEST_ASSERT_EQUAL_UINT(1, registeredCount);
    TEST_ASSERT_EQUAL_PTR(&WIFI_device, registeredDevices[0].device);
}

void wmTxLifecycleUpdatesArmingOnlyOnChanges()
{
    WmLifecycleTestArming::serialState().invalidate();
    WmLifecycleTestArming::wirelessState().observe(false, 10);
    events = 0;
    WmTxLifecycle::updateArming(10);
    TEST_ASSERT_FALSE(isArmed);
    TEST_ASSERT_EQUAL_UINT(0, events);
    WmTxLifecycle::updateArming(110);
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT(1, events);
    TEST_ASSERT_EQUAL_UINT32(EVENT_ARM_FLAG_CHANGED, lastEvent);
    WmTxLifecycle::updateArming(111);
    TEST_ASSERT_EQUAL_UINT(1, events);
    WmLifecycleTestArming::wirelessState().observe(false, 112);
    WmTxLifecycle::updateArming(112);
    TEST_ASSERT_FALSE(isArmed);
    TEST_ASSERT_EQUAL_UINT(2, events);

    WmLifecycleTestArming::sourceChanged(WmLifecycleTestArming::RcInput::Wireless);
    fallbackCalls = 0;
    WmTxLifecycle::updateArming(212);
    TEST_ASSERT_EQUAL_UINT(1, fallbackCalls);
    WmTxLifecycle::updateArming(213);
    TEST_ASSERT_EQUAL_UINT(1, fallbackCalls);
}

void wmTxLifecycleConfiguresOnlyBridgeSerial()
{
    HardwareSerial original;
    Stream *usb = &original;
    Stream *backpack = &original;
    bridgeMode = false;
    TEST_ASSERT_FALSE(WmTxLifecycle::setupBridgeSerial(usb, backpack));
    TEST_ASSERT_EQUAL_PTR(&original, usb);
    TEST_ASSERT_EQUAL_PTR(&original, backpack);

    bridgeMode = true;
    TEST_ASSERT_TRUE(WmTxLifecycle::setupBridgeSerial(usb, backpack));
    TEST_ASSERT_EQUAL_PTR(&lifecycleSerial, usb);
    TEST_ASSERT_NOT_EQUAL(&original, backpack);
    TEST_ASSERT_EQUAL_INT(WMTX_ESPNOW_UART_BAUD, lifecycleSerial.baud);
    TEST_ASSERT_EQUAL_UINT(0, lifecycleSerial.timeout);
    delete backpack;
}

void wmTxLifecycleStartsReadyInputOnce()
{
    using WmTxBridge::StartupSource;
    connectionState = disconnected;
    WmAnalog::readyFlag.store(false);
    TEST_ASSERT_FALSE(WmTxLifecycle::takeReadyInput());
    WmAnalog::readyFlag.store(true);
    connectionState = wifiUpdate;
    TEST_ASSERT_FALSE(WmTxLifecycle::takeReadyInput());
    connectionState = disconnected;
    TEST_ASSERT_TRUE(WmTxLifecycle::takeReadyInput());
    TEST_ASSERT_FALSE(WmTxLifecycle::takeReadyInput());
    WmTxEspNow::startup.source.store(StartupSource::Analog);
    TEST_ASSERT_FALSE(WmTxLifecycle::takeReadyInput());
}
