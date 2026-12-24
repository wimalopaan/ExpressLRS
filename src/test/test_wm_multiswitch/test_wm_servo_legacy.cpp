#define TARGET_RX 1
#define WMEXTENSION 1

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include "../../src/rx_wmextension.h"
#include <unity.h>

namespace
{
int16_t drives[] = {2};
int lastGpioValue, gpioWrites;
}

#define PWM_OUTPUT_DRIVE drives
#define PWM_OUTPUT_DRIVE_COUNT 1
static void digitalWrite(int, int value) { lastGpioValue = value; ++gpioWrites; }

struct TestReceiver
{
    MultiSwitch switches;
    const MultiSwitch &multiSwitch() const { return switches; }
};

#define RX_ENDPOINT_H
#define RXEndpoint TestReceiver
#define crsfReceiver testLegacyReceiver
#define WmServoOutputs WmServoOutputsLegacyTest
#include "../../lib/ServoOutput/WmServoOutputs.cpp"
#undef WmServoOutputs
#undef crsfReceiver
#undef RXEndpoint

TestReceiver testLegacyReceiver;
int wmServoTestLastDuty();
int wmServoTestLastPulse();

void wmLegacyServoPreservesSwitchAndFailsafe()
{
    using namespace WmServoOutputsLegacyTest;
    int8_t pins[PWM_MAX_CHANNELS];
    pwm_channel_t channels[PWM_MAX_CHANNELS]{};
    uint16_t values[PWM_MAX_CHANNELS];
    for (unsigned ch = 0; ch < PWM_MAX_CHANNELS; ++ch)
    {
        pins[ch] = UNDEF_PIN;
        values[ch] = UINT16_MAX;
    }
    pins[0] = 4;
    bool initialized = true;
    uint32_t lastUpdate = 1;
    Context ctx{pins, channels, values, initialized, lastUpdate};
    rx_config_pwm_t channel{};
    channel.setMode(somOnOff);

    TEST_ASSERT_TRUE(writeLegacy(ctx, 0, 1400, channel));
    TEST_ASSERT_EQUAL(0, lastGpioValue);
    uint8_t frame[] = {CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET, 240, 1};
    testLegacyReceiver.switches.decode(frame, sizeof(frame));
    writeLegacy(ctx, 0, 1400, channel);
    TEST_ASSERT_EQUAL(1, lastGpioValue);
    const int writes = gpioWrites;
    writeLegacy(ctx, 0, 1400, channel);
    TEST_ASSERT_EQUAL(writes, gpioWrites);

    setFailsafe(true);
    writeLegacy(ctx, 0, 1200, channel);
    TEST_ASSERT_EQUAL(0, lastGpioValue);
    TEST_ASSERT_EQUAL(UINT16_MAX, values[0]);
    setFailsafe(false);
    writeLegacy(ctx, 0, 1200, channel);
    TEST_ASSERT_EQUAL(1, lastGpioValue);
    frame[3] = 0;
    testLegacyReceiver.switches.decode(frame, sizeof(frame));
    writeLegacy(ctx, 0, 1200, channel);
    TEST_ASSERT_EQUAL(0, lastGpioValue);

    writeOnOff(0, 4, true);
    TEST_ASSERT_EQUAL(1, lastGpioValue);
    channel.setMode(som10KHzDuty);
    writeLegacy(ctx, 0, 2200, channel);
    TEST_ASSERT_EQUAL(1000, wmServoTestLastDuty());
    channel.setMode(som50Hz);
    channel.val.narrow = 1;
    writeLegacy(ctx, 0, 1600, channel);
    TEST_ASSERT_EQUAL(800, wmServoTestLastPulse());
}
