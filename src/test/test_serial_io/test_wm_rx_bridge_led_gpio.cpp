#define TARGET_RX 1
#define WMEXTENSION 1
#define WMESPNOW 1

#include "targets.h"
#include "common.h"
#include <unity.h>

namespace
{
int redPin = 0;
int greenPin = 1;
int bluePin = UNDEF_PIN;
int redInverted = 1;
int greenInverted = 1;
int blueInverted = 1;
int pinValue[3]{};
bool paired = false;
bool active = false;
}

#undef GPIO_PIN_LED_RED
#undef GPIO_PIN_LED_GREEN
#undef GPIO_PIN_LED_BLUE
#undef GPIO_LED_RED_INVERTED
#undef GPIO_LED_GREEN_INVERTED
#undef GPIO_LED_BLUE_INVERTED
#define GPIO_PIN_LED_RED redPin
#define GPIO_PIN_LED_GREEN greenPin
#define GPIO_PIN_LED_BLUE bluePin
#define GPIO_LED_RED_INVERTED redInverted
#define GPIO_LED_GREEN_INVERTED greenInverted
#define GPIO_LED_BLUE_INVERTED blueInverted
#define HIGH 1
#define LOW 0
#define OUTPUT 1

static void pinMode(int, int) {}
static void digitalWrite(int pin, int value) { pinValue[pin] = value; }

#define LED_device TestBridgeLED_device
#include "../../lib/LED/devLED.cpp"
#undef LED_device

bool InBindingMode = false;

namespace WmRxOutput
{
bool controlPaired() { return paired; }
bool bridgeActive() { return active; }
}

void test_wm_rx_bridge_gpio_status_and_transitions()
{
    nativeClockMs() = 0;
    connectionState = disconnected;
    InBindingMode = false;
    wifiModeActive = false;
    TEST_ASSERT_TRUE(TestBridgeLED_device.initialize());
    TestBridgeLED_device.start();
    TEST_ASSERT_EQUAL_INT(1, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(1, pinValue[1]);

    paired = true;
    TEST_ASSERT_EQUAL_INT(50, TestBridgeLED_device.event());
    TEST_ASSERT_EQUAL_INT(0, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(1, pinValue[1]);
    nativeClockMs() = 100;
    TestBridgeLED_device.timeout();
    TEST_ASSERT_EQUAL_INT(1, pinValue[0]);
    nativeClockMs() = 1000;
    TestBridgeLED_device.timeout();
    TEST_ASSERT_EQUAL_INT(0, pinValue[0]);

    active = true;
    TEST_ASSERT_EQUAL_INT(DURATION_NEVER, TestBridgeLED_device.event());
    TEST_ASSERT_EQUAL_INT(1, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(0, pinValue[1]);
    InBindingMode = true;
    TEST_ASSERT_EQUAL_INT(100, TestBridgeLED_device.event());
    TEST_ASSERT_EQUAL_INT(0, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(1, pinValue[1]);
    InBindingMode = false;
    TestBridgeLED_device.event();
    wifiModeActive = true;
    TEST_ASSERT_EQUAL_INT(20, TestBridgeLED_device.event());
    TEST_ASSERT_EQUAL_INT(0, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(1, pinValue[1]);

    wifiModeActive = false;
    TestBridgeLED_device.event();
    paired = false;
    active = false;
    TestBridgeLED_device.event();
    TEST_ASSERT_EQUAL_INT(1, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(1, pinValue[1]);

    redPin = UNDEF_PIN;
    greenPin = UNDEF_PIN;
    bluePin = 2;
    TestBridgeLED_device.initialize();
    paired = true;
    TestBridgeLED_device.event();
    TEST_ASSERT_EQUAL_INT(0, pinValue[2]);
    paired = false;
    TestBridgeLED_device.event();
    TEST_ASSERT_EQUAL_INT(1, pinValue[2]);

    redPin = 0;
    greenPin = 1;
    bluePin = 2;
    redInverted = greenInverted = blueInverted = 0;
    TestBridgeLED_device.initialize();
    paired = true;
    active = true;
    TestBridgeLED_device.event();
    TEST_ASSERT_EQUAL_INT(0, pinValue[0]);
    TEST_ASSERT_EQUAL_INT(1, pinValue[1]);
    TEST_ASSERT_EQUAL_INT(0, pinValue[2]);
    nativeClockMs() = 0;
}
