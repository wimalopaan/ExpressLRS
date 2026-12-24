#if defined(TARGET_RX)

#include "WmWebRx.h"
#include "common.h"

#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(PLATFORM_ESP32)
#include "WmMultiSwitchDevice.h"
#include "config.h"
#include "RxRadioMode.h"
#endif
#if defined(WMEXTENSION) && defined(WMESPNOW)
#include "OTA.h"
#include "logging.h"
#include "../../src/rx_espnow.h"
#endif
#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32) && defined(WMESCAPE32_USE_SIMULTANEOUSLY)
#include "../../src/rx-serial/SerialESCape32.h"
#endif

namespace WmWeb
{
#if defined(WMEXTENSION) && (defined(WMESPNOW) || (defined(WMMULTISWITCH) && defined(PLATFORM_ESP32)))
LinkActiveAction linkActiveAction()
{
#ifdef HAS_WM_MULTISWITCH
    if (isMultiswitchUartMode())
        return LinkActiveAction::StopRadio;
#endif
#if defined(WMESPNOW)
    if (EspNowConnector::enabled())
    {
        // Changing the Wi-Fi channel must not interrupt an armed ESP-NOW link.
        if (isArmed)
        {
            DBGLN("WiFi update unavailable while ESP-NOW is armed");
            return LinkActiveAction::Reject;
        }
        return LinkActiveAction::StopRadio;
    }
#endif
    return LinkActiveAction::Continue;
}
#endif

#if defined(WMEXTENSION) && defined(WMESPNOW)
bool waitForEspNow()
{
    return !espNow.stopped();
}

bool retryWifiEvent()
{
    return connectionState == wifiUpdate || connectionState > FAILURE_STATES;
}
#endif

#ifdef HAS_WM_MULTISWITCH
uint16_t pwmFeatures(unsigned channel, int8_t pin)
{
    uint16_t features = 0;
    if (pin != UNDEF_PIN && !isPrimarySerialPin(pin))
    {
        if (channel < WmMultiSwitch::Outputs) features |= 512;
        if (pin != GPIO_PIN_BUTTON) features |= 1024;
    }
    return features;
}
#endif

#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32) && defined(WMESCAPE32_USE_SIMULTANEOUSLY)
void radioStopped()
{
    reconfigureSerials = true;
}
#endif
}
#endif
