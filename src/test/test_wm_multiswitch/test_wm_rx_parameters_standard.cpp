#define TARGET_RX 1
#undef WMEXTENSION
#undef WMMULTISWITCH
#define WmPwmConfig WmPwmConfigStandardTest
#define WmRxParameters WmRxParametersStandardTest

#include "../../lib/rx-crsf/WmRxParameters.h"
#include <unity.h>
#include <cstring>

void standardRxParametersKeepOriginalModes()
{
    char modes[16] = "base";
    WmRxParameters::appendOutputModes(modes, 1);
    TEST_ASSERT_EQUAL_STRING("base", modes);
    TEST_ASSERT_EQUAL_STRING("", WM_RX_PWM_MODE_SUFFIX);
    TEST_ASSERT_EQUAL_STRING("", WM_RX_SERIAL_PROTOCOL_SUFFIX);
    TEST_ASSERT_EQUAL_STRING(";", WmRxParameters::DisabledOption);
    TEST_ASSERT_EQUAL_UINT8(CRSF_NUM_CHANNELS, WmRxParameters::InputChannels);
    TEST_ASSERT_FALSE(WmPwmConfig::preservesMode(somPwm));
    TEST_ASSERT_FALSE(WmPwmConfig::preservesMode(somMultiSwitch));
}
