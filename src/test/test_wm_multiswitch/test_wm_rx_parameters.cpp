#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#define WMCRSF_CHAN_EXT 1
#define HAS_WM_MULTISWITCH 1

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include <unity.h>

namespace
{
int16_t hardwarePins[] = {4, 5, 6, 7, 8, 9, 10, 11, 12};
struct ParameterTestConfig
{
    rx_config_pwm_t pins[PWM_MAX_CHANNELS]{};
    const rx_config_pwm_t *GetPwmChannel(uint8_t ch) const { return &pins[ch]; }
} parameterConfig;
}

#define GPIO_PIN_PWM_OUTPUTS hardwarePins
#define GPIO_PIN_PWM_OUTPUTS_COUNT 9
#define GPIO_PIN_BUTTON 5
#define config parameterConfig
#define WmPwmConfig WmPwmConfigIntegratedTest
#define WmRxParameters WmRxParametersIntegratedTest
#include "../../lib/rx-crsf/WmRxParameters.cpp"
#undef config

void wmRxParameterModesPreserveIndicesAndPinRules()
{
    char modes[128];
    TEST_ASSERT_EQUAL_UINT8(CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS, WmRxParameters::InputChannels);
    TEST_ASSERT_EQUAL_STRING(";Disabled", WmRxParameters::DisabledOption);
    TEST_ASSERT_EQUAL_STRING(";;MultiSwitch;Switch Status", WM_RX_PWM_MODE_SUFFIX);
    TEST_ASSERT_TRUE(WmPwmConfig::preservesMode(somPwm));
    TEST_ASSERT_TRUE(WmPwmConfig::preservesMode(somMultiSwitch));
    TEST_ASSERT_TRUE(WmPwmConfig::preservesMode(somMultiStatus));
    TEST_ASSERT_FALSE(WmPwmConfig::preservesMode(somSerial));

    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 1);
    TEST_ASSERT_EQUAL_STRING("base;;;MultiSwitch;Switch Status", modes);
    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 2);
    TEST_ASSERT_EQUAL_STRING("base;;;MultiSwitch", modes);
    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 3);
    TEST_ASSERT_EQUAL_STRING("base;;", modes);
    hardwarePins[3] = UNDEF_PIN;
    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 4);
    TEST_ASSERT_EQUAL_STRING("base;;", modes);
    hardwarePins[3] = 7;
    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 9);
    TEST_ASSERT_EQUAL_STRING("base;;;;Switch Status", modes);

    parameterConfig.pins[4].setMode(somMultiStatus);
    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 1);
    TEST_ASSERT_EQUAL_STRING("base;;;MultiSwitch", modes);
    strcpy(modes, "base");
    WmRxParameters::appendOutputModes(modes, 5);
    TEST_ASSERT_EQUAL_STRING("base;;;MultiSwitch;Switch Status", modes);
}
