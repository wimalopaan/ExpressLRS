#define TARGET_RX 1
#undef WMEXTENSION
#undef WMMULTISWITCH

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include <unity.h>

namespace
{
int16_t drives[] = {2};
int lastGpioValue;
}

#define PWM_OUTPUT_DRIVE drives
#define PWM_OUTPUT_DRIVE_COUNT 1
static void digitalWrite(int, int value) { lastGpioValue = value; }
#define WmServoOutputs WmServoOutputsStandardTest
#include "../../lib/ServoOutput/WmServoOutputs.cpp"
#undef WmServoOutputs

int wmServoTestLastPulse();

void standardServoKeepsInversionAndPulseWidth()
{
    WmServoOutputsStandardTest::writeOnOff(0, 4, true);
    TEST_ASSERT_EQUAL(0, lastGpioValue);
    rx_config_pwm_t channel{};
    channel.val.narrow = 1;
    WmServoOutputsStandardTest::writePulse(0, 1600, channel);
    TEST_ASSERT_EQUAL(1600, wmServoTestLastPulse());
}
