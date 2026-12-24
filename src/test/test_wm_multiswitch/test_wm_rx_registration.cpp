#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#define HAS_WM_MULTISWITCH 1
#undef WMESPNOW

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include <unity.h>

namespace
{
int16_t hardwarePins[] = {4};
bool hasServoOutput;
unsigned calls[4], callCount;
struct RegistrationConfig
{
    rx_config_pwm_t pins[PWM_MAX_CHANNELS]{};
    const rx_config_pwm_t *GetPwmChannel(uint8_t ch) const { return &pins[ch]; }
} registrationConfig;
}

class RegistrationTestEndpoint
{
public:
    void registerWmParameters();
    void refreshWmParameters();
    void registerEspNowParameters() { calls[callCount++] = 1; }
    void registerMultiswitchParameters() { calls[callCount++] = 2; }
    void refreshEspNowChannel() { calls[callCount++] = 3; }
};

#define WMESPNOW 1
#define GPIO_PIN_PWM_OUTPUTS hardwarePins
#define GPIO_PIN_PWM_OUTPUTS_COUNT 1
#define GPIO_PIN_BUTTON 5
#define OPT_HAS_SERVO_OUTPUT hasServoOutput
#define RX_ENDPOINT_H
#define RXEndpoint RegistrationTestEndpoint
#define config registrationConfig
#define WmPwmConfig WmPwmConfigRegistrationTest
#define WmRxParameters WmRxParametersRegistrationTest
#undef UNIT_TEST
#include "../../lib/rx-crsf/WmRxParameters.cpp"
#define UNIT_TEST 1
#undef config

void wmRxParameterRegistrationKeepsOrderAndGating()
{
    RegistrationTestEndpoint endpoint;
    callCount = 0;
    hasServoOutput = true;
    endpoint.registerWmParameters();
    TEST_ASSERT_EQUAL_UINT(2, callCount);
    TEST_ASSERT_EQUAL_UINT(1, calls[0]);
    TEST_ASSERT_EQUAL_UINT(2, calls[1]);
    endpoint.refreshWmParameters();
    TEST_ASSERT_EQUAL_UINT(3, calls[2]);

    callCount = 0;
    hasServoOutput = false;
    endpoint.registerWmParameters();
    TEST_ASSERT_EQUAL_UINT(1, callCount);
    TEST_ASSERT_EQUAL_UINT(1, calls[0]);
}
