#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#define HAS_WM_MULTISWITCH 1

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include "WmMultiSwitchDevice.h"
#include "RxRadioMode.h"
#include <unity.h>

namespace
{
int16_t hardwarePins[] = {4, 5, 6, 7, 8, 9, 10, 11};
int16_t drives[] = {0, 0, 0, 0, 2, 0, 0, 0};
int gpioMode[32], gpioValue[32], gpioWrites[32];
unsigned allocations, releases, dutyWrites, pulseWrites;
int lastDuty, lastPulse;
bool uartValid, pwmEnabled;
#if defined(WMESPNOW) && !defined(WMESPNOW_SLAVE)
bool bridgeActive;
#endif
uint8_t lq = 100;
unsigned updates, commands;
bool updateValid;
uint8_t updateEnabled;
int updateStatus;
std::array<uint8_t, WmMultiSwitch::Outputs> outputDuties{};

struct TestConfig
{
    rx_config_pwm_t pins[PWM_MAX_CHANNELS]{};
    const rx_config_pwm_t *GetPwmChannel(uint8_t ch) const { return &pins[ch]; }
} testConfig;
}

#define GPIO_PIN_PWM_OUTPUTS hardwarePins
#define GPIO_PIN_PWM_OUTPUTS_COUNT 8
#define PWM_OUTPUT_DRIVE drives
#define PWM_OUTPUT_DRIVE_COUNT 8
#define GPIO_PIN_BUTTON 5
#define OUTPUT 1
#define INPUT_PULLUP 2
static void pinMode(int pin, int mode) { gpioMode[pin] = mode; }
static void digitalWrite(int pin, int value) { gpioValue[pin] = value; ++gpioWrites[pin]; }

namespace WmMultiSwitch
{
void enableCommands();
bool uartConnected(uint32_t);
void update(uint32_t, bool, uint8_t, int);
const std::array<uint8_t, Outputs> &duties();
bool usesPwm(unsigned);
}

#define config testConfig
#define WmServoOutputs WmServoOutputsIntegratedTest
#include "../../lib/ServoOutput/WmServoOutputs.cpp"
#undef WmServoOutputs
#undef config

PWMController PWM;
pwm_channel_t PWMController::allocateLedc(uint8_t, uint32_t, pwm_polarity_t) { ++allocations; return 3; }
void PWMController::release(pwm_channel_t) { ++releases; }
void PWMController::setDuty(pwm_channel_t, uint16_t duty) { ++dutyWrites; lastDuty = duty; }
void PWMController::setMicroseconds(pwm_channel_t, uint16_t us) { ++pulseWrites; lastPulse = us; }
int wmServoTestLastDuty() { return lastDuty; }
int wmServoTestLastPulse() { return lastPulse; }
bool isPrimarySerialPin(int8_t pin) { return pin == 6; }
RxRadioMode rxRadioMode = RxRadioMode::Ota;
connectionState_e connectionState = disconnected;
bool connectionHasModelMatch = true;
bool teamraceHasModelMatch = true;
uint8_t getLq() { return lq; }

#if defined(WMESPNOW) && !defined(WMESPNOW_SLAVE)
namespace WmRxOutput
{
bool bridgeActive() { return ::bridgeActive; }
}
#endif

namespace WmMultiSwitch
{
void enableCommands() { ++commands; }
bool uartConnected(uint32_t) { return uartValid; }
void update(uint32_t, bool valid, uint8_t enabled, int status)
{
    ++updates;
    updateValid = valid;
    updateEnabled = enabled;
    updateStatus = status;
}
const std::array<uint8_t, Outputs> &duties() { return outputDuties; }
bool usesPwm(unsigned ch) { return ch == 4 && pwmEnabled; }
}

void wmServoOutputsPreservePinOwnershipAndUpdates()
{
    using namespace WmServoOutputsIntegratedTest;
    int8_t pins[PWM_MAX_CHANNELS];
    pwm_channel_t channels[PWM_MAX_CHANNELS];
    uint16_t values[PWM_MAX_CHANNELS];
    bool initialized = false;
    uint32_t lastUpdate = 0;
    for (unsigned ch = 0; ch < PWM_MAX_CHANNELS; ++ch)
    {
        pins[ch] = UNDEF_PIN;
        channels[ch] = -1;
        values[ch] = UINT16_MAX;
        testConfig.pins[ch].setMode(somMultiSwitch);
    }
    Context ctx{pins, channels, values, initialized, lastUpdate};

    idlePins(7);
    TEST_ASSERT_EQUAL(OUTPUT, gpioMode[4]);
    TEST_ASSERT_EQUAL(0, gpioMode[5]);
    TEST_ASSERT_EQUAL(0, gpioMode[6]);
    TEST_ASSERT_EQUAL(0, gpioMode[7]);
    TEST_ASSERT_EQUAL(OUTPUT, gpioMode[8]);
    TEST_ASSERT_EQUAL(1, gpioValue[8]);

    for (unsigned ch = 0; ch < 8; ++ch)
    {
        pins[ch] = hardwarePins[ch];
        const auto mode = ch == 3 ? somMultiStatus : somMultiSwitch;
        testConfig.pins[ch].setMode(mode);
        TEST_ASSERT_TRUE(configurePin(ch, pins[ch], mode));
    }
    TEST_ASSERT_EQUAL(UNDEF_PIN, pins[2]);
    TEST_ASSERT_EQUAL(UNDEF_PIN, pins[3]);
    TEST_ASSERT_EQUAL(INPUT_PULLUP, gpioMode[7]);
    TEST_ASSERT_TRUE(ownsOutput(0));
    TEST_ASSERT_FALSE(ownsOutput(2));
    TEST_ASSERT_TRUE(isSwitchMode(somMultiSwitch));
    TEST_ASSERT_TRUE(isSwitchMode(somMultiStatus));
    TEST_ASSERT_FALSE(isSwitchMode(somOnOff));
    TEST_ASSERT_TRUE(skipConnectedInitialization(3, somMultiStatus, ctx));
    int8_t extraStatusPin = 9;
    const int previousMode = gpioMode[9];
    TEST_ASSERT_TRUE(configurePin(5, extraStatusPin, somMultiStatus));
    TEST_ASSERT_EQUAL(UNDEF_PIN, extraStatusPin);
    TEST_ASSERT_EQUAL(previousMode, gpioMode[9]);
    initializationComplete();
    TEST_ASSERT_EQUAL_UINT(1, commands);

    testConfig.pins[1].setMode(somOnOff);
    releaseChangedPins(ctx);
    TEST_ASSERT_EQUAL(UNDEF_PIN, pins[1]);
    TEST_ASSERT_EQUAL(0, gpioWrites[5]);

    rxRadioMode = RxRadioMode::MultiswitchUart;
    int8_t buttonPin = GPIO_PIN_BUTTON;
    TEST_ASSERT_TRUE(configurePin(1, buttonPin, somMultiSwitch));
    TEST_ASSERT_EQUAL(UNDEF_PIN, buttonPin);
    int8_t ordinaryPin = 12;
    TEST_ASSERT_TRUE(configurePin(8, ordinaryPin, somOnOff));
    TEST_ASSERT_EQUAL(UNDEF_PIN, ordinaryPin);

    connectionState = disconnected;
    pwmEnabled = true;
    outputDuties[4] = 45;
    update(10, ctx, 1000);
    TEST_ASSERT_EQUAL_UINT(1, updates);
    TEST_ASSERT_FALSE(updateValid);
    TEST_ASSERT_EQUAL_UINT8(0, updateEnabled);
    TEST_ASSERT_EQUAL(-1, updateStatus);
    TEST_ASSERT_EQUAL_UINT(0, allocations);

    uartValid = true;
    update(11, ctx, 1000);
    TEST_ASSERT_TRUE(updateValid);
    TEST_ASSERT_EQUAL_UINT8(0xf1, updateEnabled);
    TEST_ASSERT_EQUAL(7, updateStatus);
    TEST_ASSERT_EQUAL_UINT(1, allocations);
    TEST_ASSERT_EQUAL(450, lastDuty);
    TEST_ASSERT_EQUAL(3, channels[4]);
    update(12, ctx, 1000);
    TEST_ASSERT_EQUAL_UINT(1, dutyWrites);

    pwmEnabled = false;
    update(13, ctx, 1000);
    TEST_ASSERT_EQUAL_UINT(1, releases);
    TEST_ASSERT_EQUAL(-1, channels[4]);
    TEST_ASSERT_EQUAL(0, gpioValue[8]);
    TEST_ASSERT_EQUAL(0, lastDuty);

    initialized = true;
    rxRadioMode = RxRadioMode::Ota;
    connectionState = connected;
    lastUpdate = UINT32_MAX - 100;
    update(10, ctx, 1000);
    TEST_ASSERT_TRUE(updateValid);
    update(1000, ctx, 1000);
    TEST_ASSERT_FALSE(updateValid);
    lastUpdate = 1000;
    lq = 0;
    update(1000, ctx, 1000);
    TEST_ASSERT_FALSE(updateValid);
#if defined(WMESPNOW) && !defined(WMESPNOW_SLAVE)
    connectionState = disconnected;
    bridgeActive = true;
    update(1000, ctx, 1000);
    TEST_ASSERT_TRUE(updateValid);
    bridgeActive = false;
    connectionState = connected;
#endif
    lq = 100;
    connectionHasModelMatch = false;
    update(1000, ctx, 1000);
    TEST_ASSERT_FALSE(updateValid);
    connectionHasModelMatch = true;
    testConfig.pins[3].setMode(somOnOff);
    update(1000, ctx, 1000);
    TEST_ASSERT_TRUE(updateValid);
    TEST_ASSERT_EQUAL(-1, updateStatus);

    pwmEnabled = true;
    update(1001, ctx, 1000);
    TEST_ASSERT_EQUAL_UINT(2, allocations);
    testConfig.pins[4].setMode(somSerial);
    releaseChangedPins(ctx);
    TEST_ASSERT_EQUAL_UINT(2, releases);
    TEST_ASSERT_EQUAL(UNDEF_PIN, pins[4]);
    releaseChangedPins(ctx);
    TEST_ASSERT_EQUAL_UINT(2, releases);
    TEST_ASSERT_EQUAL(UINT16_MAX, values[4]);
}

void wmServoWifiReleasesOnlyOwnedResources()
{
    using namespace WmServoOutputsIntegratedTest;
    int8_t pins[PWM_MAX_CHANNELS];
    pwm_channel_t channels[PWM_MAX_CHANNELS];
    uint16_t values[PWM_MAX_CHANNELS]{};
    for (unsigned ch = 0; ch < PWM_MAX_CHANNELS; ++ch)
    {
        pins[ch] = UNDEF_PIN;
        channels[ch] = -1;
    }
    bool initialized = false;
    uint32_t lastUpdate = 0;
    Context ctx{pins, channels, values, initialized, lastUpdate};
    pins[1] = GPIO_PIN_BUTTON;
    channels[1] = 9;
    const unsigned before = releases;
    releaseWifiPin(1, ctx);
    TEST_ASSERT_EQUAL_UINT(before, releases);
    TEST_ASSERT_EQUAL(9, channels[1]);

    pins[4] = 8;
    channels[4] = 3;
    releaseWifiPin(4, ctx);
    TEST_ASSERT_EQUAL_UINT(before + 1, releases);
    TEST_ASSERT_EQUAL(-1, channels[4]);
    TEST_ASSERT_EQUAL(0, lastDuty);
    TEST_ASSERT_EQUAL(1, gpioValue[8]);
    pins[4] = UNDEF_PIN;
    releaseChangedPins(ctx);
    TEST_ASSERT_EQUAL_UINT(before + 1, releases);
}
