#if defined(TARGET_TX) && defined(WMEXTENSION) && (defined(WMESPNOW) || defined(WMRXTX_ANALOG))

#include "wm_tx_lifecycle.h"
#include "common.h"
#include "device.h"

#if defined(WMRXTX_ANALOG)
#include "OTA.h"
#include "WmAnalogArming.h"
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
    static bool notifiedArmed = false;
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
    if (!standalone())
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

#if defined(WMESPNOW) && defined(WMRXTX_ANALOG)
bool takeReadyInput()
{
    static bool selectedInputStarted = false;
    const auto source = WmTxEspNow::startup.source.load();
    if (!selectedInputStarted && connectionState < wifiUpdate &&
        ((source == WmTxBridge::StartupSource::Wireless && WmTxEspNow::wirelessRcMicros.load()) ||
         (source == WmTxBridge::StartupSource::Analog && WmTxEspNow::analogReady.load())))
    {
        selectedInputStarted = true;
        return true;
    }
    return false;
}
#endif
}
#endif
