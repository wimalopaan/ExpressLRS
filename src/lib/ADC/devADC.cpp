#include "targets.h"
#if defined(TARGET_TX)
#include "common.h"
#include "devADC.h"
#include "logging.h"
#include "WmAnalog.h"
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include "options.h"
#endif
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRXTX_ANALOG)
#include "WmTxEspNow.h"
#endif

static volatile int analogReadings[ADC_MAX_DEVICES];

int getADCReading(adc_reading reading)
{
    return analogReadings[reading];
}

#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
static bool initialize()
{
    return WmAnalog::initialize();
}
#endif

static int start()
{
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    if (!firmwareOptions.is_airport && WmAnalog::start())
    {
        WmAnalog::sample(true);
        WmAnalog::setReady();
#if defined(WMESPNOW)
        WmTxEspNow::analogReady.store(true);
#endif
        return DURATION_IMMEDIATELY;
    }
#endif
#if defined(GPIO_PIN_JOYSTICK)
    if (GPIO_PIN_JOYSTICK != UNDEF_PIN)
    {
        return DURATION_IMMEDIATELY;
    }
#endif
#if defined(GPIO_PIN_PA_PDET)
    if (GPIO_PIN_PA_PDET != UNDEF_PIN)
    {
        return DURATION_IMMEDIATELY;
    }
#endif
    return DURATION_NEVER;
}

static int timeout()
{
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRXTX_ANALOG)
    if (connectionState >= wifiUpdate)
        return ADC_READING_PERIOD_MS;
#endif
    extern volatile bool busyTransmitting;
    static bool fullWait = true;

    // if called because of a full-timeout and the main loop is transmitting then we will
    // leave the fullWait flag true and return with an immediate timeout so we can wait for
    // the main loop to finish transmitting, which will pop us into the next state.
    if (fullWait && busyTransmitting && connectionState < MODE_STATES) return DURATION_IMMEDIATELY;
    fullWait = false;

    // If the main loop is NOT transmitting then return with an immediate timeout until it transitions
    // to transmitting
    if (!busyTransmitting && connectionState < MODE_STATES) return DURATION_IMMEDIATELY;

    // If we reach this point we are assured that the main loop has just transitioned from
    // not transmitting to transmitting, so it's safe to read the ADC
#if defined(GPIO_PIN_JOYSTICK)
    if (GPIO_PIN_JOYSTICK != UNDEF_PIN)
    {
#if defined(PLATFORM_ESP32)
        analogReadings[ADC_JOYSTICK] = analogReadMilliVolts(GPIO_PIN_JOYSTICK);
#else
        analogReadings[ADC_JOYSTICK] = analogRead(GPIO_PIN_JOYSTICK);
#endif
    }
#endif
#if defined(GPIO_PIN_PA_PDET)
    if (GPIO_PIN_PA_PDET != UNDEF_PIN)
    {
        analogReadings[ADC_PA_PDET] = analogReadMilliVolts(GPIO_PIN_PA_PDET);
    }
#endif
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    if (!firmwareOptions.is_airport && connectionState < wifiUpdate)
        WmAnalog::sample();
#endif
    fullWait = true;
    return ADC_READING_PERIOD_MS;
}

device_t ADC_device = {
    #if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    .initialize = initialize,
    #else
    .initialize = nullptr,
    #endif
    .start = start,
    .event = nullptr,
    .timeout = timeout,
};
#endif
