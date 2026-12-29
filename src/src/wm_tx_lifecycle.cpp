#if defined(TARGET_TX) && defined(WMEXTENSION) && (defined(WMESPNOW) || defined(WMRXTX_ANALOG))

#include "wm_tx_lifecycle.h"
#include "common.h"
#include "device.h"

#if defined(WMRXTX_ANALOG)
#include "OTA.h"
#include "WmAnalogArming.h"
#include "WmAnalog.h"
#include "options.h"
#endif

#if defined(WMESPNOW)
#include "WmTxEspNow.h"
#include "devButton.h"
#include "devLED.h"
#include "devWIFI.h"
#include "helpers.h"
#include "logging.h"

#ifndef WMTX_ESPNOW_UART_BAUD
#define WMTX_ESPNOW_UART_BAUD 400000
#endif
static_assert(WMTX_ESPNOW_UART_BAUD > 0, "Invalid TX ESP-NOW UART baud rate");

namespace
{
device_affinity_t bridgeDevices[] = {
    {&TX_ESPNOW_device, 1},
    {&LED_device, 0},
    {&RGB_device, 0},
    {&WIFI_device, 0},
    {&Button_device, 0},
};
device_affinity_t invalidBridgeDevices[] = {
    {&WIFI_device, 0},
};
bool standaloneBridge = false;
}
#endif

namespace WmTxLifecycle
{
#if defined(WMRXTX_ANALOG)
void initializeArming()
{
    (void)WmAnalogArming::serialState();
    (void)WmAnalogArming::wirelessState();
}

void updateArming(uint32_t now)
{
    if (!WmAnalog::configured() || firmwareOptions.is_airport)
        return;
    static bool notifiedArmed = false;
    if (!WmAnalogArming::hasFreshRemote(now) &&
        WmAnalogArming::sourceChanged(WmAnalogArming::RcInput::Other))
        WmAnalog::applyRemoteFallback();
#if defined(WMCRSF_CHAN_EXT)
    static bool extendedExpired = true;
    const auto source = WmAnalogArming::selected(now);
    const bool extendedFresh = WmAnalogArming::extendedFresh(source, now);
    if (!extendedFresh && !extendedExpired)
        WmAnalog::applyRemoteFallback(16);
    extendedExpired = !extendedFresh;
#endif
    const bool analogArmed = WmAnalogArming::activeArmed(now);
    isArmed = analogArmed;
    if (notifiedArmed != analogArmed)
    {
        notifiedArmed = analogArmed;
        devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
    }
}
#endif

bool selectMode()
{
#if defined(WMESPNOW)
    const bool validRadioMode = WmTxEspNow::selectRadioMode();
    standaloneBridge = !validRadioMode || WmTxEspNow::bridgeMode();
#else
    const bool validRadioMode = true;
#endif
#if defined(WMRXTX_ANALOG)
    WmAnalogArming::setLocalActive(WmAnalog::configured() && !firmwareOptions.is_airport);
    if (!standalone() && WmAnalog::configured() && !firmwareOptions.is_airport)
        isArmed = true;
#endif
    return validRadioMode;
}

#if defined(WMESPNOW)
bool standalone() { return standaloneBridge; }

void registerStandaloneDevices(bool validRadioMode)
{
    if (validRadioMode)
        devicesRegister(bridgeDevices, ARRAY_SIZE(bridgeDevices));
    else
    {
        ERRLN("Invalid TX ESP-NOW radio or analog pin configuration");
        devicesRegister(invalidBridgeDevices, ARRAY_SIZE(invalidBridgeDevices));
    }
}

bool setupBridgeSerial(Stream *&usb, Stream *&backpack)
{
    if (!WmTxEspNow::bridgeMode())
        return false;
#if defined(PLATFORM_ESP32_C3) || defined(PLATFORM_ESP32_S3)
    USBSerial.begin(WMTX_ESPNOW_UART_BAUD);
    USBSerial.setTimeout(0);
    usb = &USBSerial;
#else
    backpack = new NullStream();
    Serial.begin(WMTX_ESPNOW_UART_BAUD);
    Serial.setTimeout(0);
    usb = &Serial;
#endif
    return true;
}
#endif

#if defined(WMRXTX_ANALOG)
bool takeReadyInput()
{
    static bool selectedInputStarted = false;
    if (!selectedInputStarted && !firmwareOptions.is_airport &&
        connectionState < wifiUpdate && WmAnalog::ready())
    {
        selectedInputStarted = true;
        return true;
    }
    return false;
}
#endif
}
#endif
