#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#define HAS_WM_MULTISWITCH 1

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include <unity.h>
#define HAS_SERIAL3 1

namespace
{
int16_t hardwarePins[] = {4};
struct ParameterTestConfig
{
    rx_config_pwm_t pins[PWM_MAX_CHANNELS]{};
    const rx_config_pwm_t *GetPwmChannel(uint8_t ch) const { return &pins[ch]; }
} parameterConfig;
}

#define GPIO_PIN_PWM_OUTPUTS hardwarePins
#define GPIO_PIN_PWM_OUTPUTS_COUNT 1
#define GPIO_PIN_BUTTON 5
#define config parameterConfig
#define WmPwmConfig WmPwmConfigSerial3Test
#define WmRxParameters WmRxParametersSerial3Test
#include "../../lib/rx-crsf/WmRxParameters.cpp"
#undef config

void wmRxParameterSerial3KeepsModeIndices()
{
    char modes[80] = "base";
    WmRxParameters::appendOutputModes(modes, 1);
    TEST_ASSERT_EQUAL_STRING("base;MultiSwitch;Switch Status", modes);
}
