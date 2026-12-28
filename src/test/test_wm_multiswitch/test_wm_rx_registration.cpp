#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#define HAS_WM_MULTISWITCH 1
#define WMSUMDV3_SWITCH 1
#define WMRGBLED_SWITCH 1
#undef WMESPNOW

#include "targets.h"
#undef TARGET_RX
#include "options.h"
#define TARGET_RX 1
#include "config.h"
#include "CRSFParameters.h"
#include <unity.h>

namespace
{
int16_t hardwarePins[] = {4};
bool hasServoOutput;
unsigned calls[6], callCount;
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
    void registerParameter(void *definition, decltype(nullptr) = nullptr, uint8_t parent = 0)
    {
        auto *field = static_cast<propertiesCommon *>(definition);
        field->id = ++fieldCount;
        field->parent = parent;
        fields[fieldCount - 1] = field;
        calls[callCount++] = 4;
    }

    propertiesCommon *fields[3]{};
    uint8_t fieldCount = 0;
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
    TEST_ASSERT_EQUAL_UINT(5, callCount);
    TEST_ASSERT_EQUAL_UINT(1, calls[0]);
    TEST_ASSERT_EQUAL_UINT(4, calls[1]);
    TEST_ASSERT_EQUAL_UINT(4, calls[2]);
    TEST_ASSERT_EQUAL_UINT(4, calls[3]);
    TEST_ASSERT_EQUAL_UINT(2, calls[4]);
    TEST_ASSERT_EQUAL_UINT(CRSF_FOLDER, endpoint.fields[0]->type);
    TEST_ASSERT_EQUAL_STRING("Multiswitch", endpoint.fields[0]->name);
    TEST_ASSERT_EQUAL_UINT(CRSF_INFO, endpoint.fields[1]->type);
    TEST_ASSERT_EQUAL_STRING("SUMD V3", endpoint.fields[1]->name);
    TEST_ASSERT_EQUAL_UINT(endpoint.fields[0]->id, endpoint.fields[1]->parent);
    TEST_ASSERT_EQUAL_UINT(CRSF_INFO, endpoint.fields[2]->type);
    TEST_ASSERT_EQUAL_STRING("RGB LEDs", endpoint.fields[2]->name);
    TEST_ASSERT_EQUAL_UINT(endpoint.fields[0]->id, endpoint.fields[2]->parent);
    endpoint.refreshWmParameters();
    TEST_ASSERT_EQUAL_UINT(3, calls[5]);

    callCount = 0;
    hasServoOutput = false;
    RegistrationTestEndpoint infoOnly;
    infoOnly.registerWmParameters();
    TEST_ASSERT_EQUAL_UINT(4, callCount);
    TEST_ASSERT_EQUAL_UINT(1, calls[0]);
    TEST_ASSERT_EQUAL_UINT(3, infoOnly.fieldCount);
}
