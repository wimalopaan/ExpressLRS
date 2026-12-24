#if defined(TARGET_RX)

#include "WmRxParameters.h"

#ifdef HAS_WM_MULTISWITCH
#include "config.h"
#include <cstring>

namespace WmRxParameters
{
void appendOutputModes(char *modes, uint8_t output)
{
#if !defined(HAS_SERIAL3)
    strcat(modes, ";;");
#endif
    const int8_t pin = GPIO_PIN_PWM_OUTPUTS[output - 1];
    if (pin != UNDEF_PIN && !isPrimarySerialPin(pin))
    {
        strcat(modes, output <= WmMultiSwitch::Outputs ? ";MultiSwitch" : ";");
        bool statusAvailable = pin != GPIO_PIN_BUTTON;
        for (unsigned ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
            if (ch != unsigned(output - 1) && config.GetPwmChannel(ch)->getMode() == somMultiStatus)
                statusAvailable = false;
        if (statusAvailable) strcat(modes, ";Switch Status");
    }
}
}
#endif

#if !defined(UNIT_TEST)
#include "RXEndpoint.h"

void RXEndpoint::registerWmParameters()
{
#if defined(WMEXTENSION) && defined(WMESPNOW)
    registerEspNowParameters();
#endif
#ifdef HAS_WM_MULTISWITCH
    if (OPT_HAS_SERVO_OUTPUT)
        registerMultiswitchParameters();
#endif
}

void RXEndpoint::refreshWmParameters()
{
#if defined(WMEXTENSION) && defined(WMESPNOW)
    refreshEspNowChannel();
#endif
}
#endif
#endif
