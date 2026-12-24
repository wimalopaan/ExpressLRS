#define TARGET_RX 1
#define WMEXTENSION 1
#undef WMMULTISWITCH
#undef WMCRSF_CHAN_EXT
#define WMESCAPE32 1
#define WmPwmConfig WmPwmConfigLegacyTest
#define WmRxParameters WmRxParametersLegacyTest

#include "../../lib/rx-crsf/WmRxParameters.h"
#include <unity.h>

void wmLegacyRxParametersKeepDisabledMode()
{
    TEST_ASSERT_EQUAL_STRING(";ESCape32", WM_RX_SERIAL_PROTOCOL_SUFFIX);
    TEST_ASSERT_EQUAL_STRING(";Disabled", WmRxParameters::DisabledOption);
    TEST_ASSERT_EQUAL_UINT8(CRSF_NUM_CHANNELS, WmRxParameters::InputChannels);
    TEST_ASSERT_TRUE(WmPwmConfig::preservesMode(somPwm));
    TEST_ASSERT_FALSE(WmPwmConfig::preservesMode(somMultiSwitch));
    TEST_ASSERT_FALSE(WmPwmConfig::preservesMode(somMultiStatus));
}
