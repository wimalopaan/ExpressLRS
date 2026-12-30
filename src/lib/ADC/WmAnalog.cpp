#include "WmAnalog.h"

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include "common.h"
#include "logging.h"
#include "devADC.h"
#include "options.h"
#include "crsf_protocol.h"
#include "../AnalogVbat/median.h"
#include "config.h"
#include "PWM.h"
#include "WmAnalogArming.h"
#include "WmAnalogPinPolicy.h"
#include <atomic>
#if defined(PLATFORM_ESP32)
#include "esp_adc_cal.h"
#endif

#define CALIBRATION_TIMEOUT_MS 10000

static int analogDead = 2;
static int analogFilterCenti = 90;
static volatile int analogReadings[MAX_ADC_CHANNELS];
std::atomic<bool> WmAnalog::readyFlag{false};

void WmAnalog::setReady() { readyFlag.store(true); }

static int gpioInputCount()
{
    return std::min(MAX_ADC_CHANNELS, GPIO_PIN_ADC_INPUTS_COUNT);
}

#ifdef WMI2C_ADS1015
static bool adsFresh[MAX_ADC_CHANNELS];
static uint16_t adsCalibrating;
#endif

uint8_t WmAnalog::localInputCount()
{
    if (!wifiCompatible())
        return 0;
    int count = gpioInputCount();
#ifdef WMI2C_ADS1015
    count += WmI2cInputs::analogCount();
#endif
    return count;
}

bool WmAnalog::configured()
{
    if (!wifiCompatible())
        return false;
    if (gpioInputCount())
        return true;
#ifdef WMI2C_ADS1015
    return hardware_int(HARDWARE_i2c_analog_count) >= 3;
#else
    return false;
#endif
}

bool WmAnalog::wifiCompatible()
{
#if defined(PLATFORM_ESP32) && defined(WMESPNOW)
    static const bool compatible = [] {
        return WmAnalogPinPolicy::wifiCompatible(
            GPIO_PIN_ADC_INPUTS, gpioInputCount(), SOC_ADC_MAX_CHANNEL_NUM,
            [](int pin) { return digitalPinToAnalogChannel(pin); });
    }();
    return compatible;
#else
    return true;
#endif
}

bool WmAnalog::rfAllowed()
{
    return WmAnalogPinPolicy::rfAllowed(firmwareOptions.is_airport, wifiCompatible());
}

static std::atomic<uint16_t> remoteFallback[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS];

void WmAnalog::setRemoteFallback(uint8_t channel, uint16_t value)
{
    if (channel < CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS)
        remoteFallback[channel].store(std::max<int>(CRSF_CHANNEL_VALUE_STD_MIN,
            std::min<int>(CRSF_CHANNEL_VALUE_STD_MAX, value)), std::memory_order_relaxed);
}

void WmAnalog::applyRemoteFallback(uint8_t firstChannel)
{
    for (int ch = std::max<int>(localInputCount(), firstChannel); ch < CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS; ++ch) {
        const uint16_t value = remoteFallback[ch].load(std::memory_order_relaxed);
        ChannelData[ch] = value ? value :
            (ch == 2 || ch == 4 ? CRSF_CHANNEL_VALUE_STD_MIN : CRSF_CHANNEL_VALUE_MID);
    }
}

struct Gauge {
    int channel = -1;
    int lowMillis = 6400;
    int highMillis = 7400;
    int scale = 60;
    int duty = 0;
};
static Gauge gauge;

struct CalibState {
    volatile uint32_t counter = 0;
};
static CalibState calibState;

void setGaugeMin(uint16_t v) { gauge.lowMillis = v; }
void setGaugeMax(uint16_t v) { gauge.highMillis = v; }
void setGaugeScale(uint16_t v) { gauge.scale = v; }
void setAnalogDeadband(uint16_t v) { analogDead = v; }
void setAnalogFilter(uint16_t v) { analogFilterCenti = v; }

bool WmAnalog::initialize()
{
#if defined(PLATFORM_ESP32)
    int atten = hardware_int(HARDWARE_vbat_atten);
    if (atten != -1) {
        analogSetPinAttenuation(hardware_pin(HARDWARE_vbat), (adc_attenuation_t)atten);
    }
#endif
    return true;
}

void startInputCalibration()
{
    if (!WmAnalog::ready() || InBindingMode ||
        WmAnalogArming::activeArmed(millis()) || connectionState >= wifiUpdate)
        return;
    calibState.counter = CALIBRATION_TIMEOUT_MS / ADC_READING_PERIOD_MS;
    for (int ch = 0; ch < WmAnalog::localInputCount(); ++ch) {
        ChannelData[ch] = CRSF_CHANNEL_VALUE_MID;
    }
    const int gpioChannels = gpioInputCount();
    int maxAdcChannels = gpioChannels;
#ifdef WMI2C_ADS1015
    adsCalibrating = 0;
    maxAdcChannels = WmAnalog::localInputCount();
#endif
    for (int ch = 0; ch < maxAdcChannels; ++ch) {
#ifdef WMI2C_ADS1015
        if (ch >= gpioChannels) {
            const int index = ch - gpioChannels;
            uint16_t value;
            ChannelData[ch] = WmI2cInputs::analogFallback(index);
            if (!WmI2cInputs::readAnalog(index, value) || !adsFresh[ch])
                continue;
            adsCalibrating |= 1U << ch;
        }
#endif
        const uint16_t chValue = analogReadings[ch];
        tx_config_t::analog_calibration_t::chan_calib c;
        c.min = c.mid = c.max = chValue;
        config.SetCalibration(ch, c, false);
    }
}

bool isInputCalbrationRunning() { return calibState.counter > 0; }

uint16_t analogToCrsf(const uint16_t ch, const uint16_t an)
{
    const tx_config_t::analog_calibration_t::chan_calib c = config.GetCalibration(ch);
    const int d = (an - c.mid);
    float dn = 0.0f;
    if (d < -(analogDead)) {
        dn = (1.0f * d) / std::max(100, (c.mid - c.min));
    }
    else if (d > (analogDead)) {
        dn = (1.0f * d) / std::max(100, (c.max - c.mid));
    }
    const int delta = dn * (CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_STD_MIN) / 2;
    const int result = CRSF_CHANNEL_VALUE_MID + delta;
    return std::max(std::min(result, CRSF_CHANNEL_VALUE_STD_MAX), CRSF_CHANNEL_VALUE_STD_MIN);
}

static bool isAnalogPin(const int8_t pin)
{
#if defined(PLATFORM_ESP32)
    return digitalPinToAnalogChannel(pin) != -1;
#else
    return pin == A0;
#endif
}

static int32_t adcToMilliVolts(uint32_t adc)
{
    const int offset = hardware_int(HARDWARE_vbat_offset);
    const int scale = hardware_int(HARDWARE_vbat_scale);
    if (offset < 0 && adc <= (uint32_t)(-offset)){
        return 0;
    }
    return (((int32_t)adc - offset) * 10000) / scale;
}

bool WmAnalog::start()
{
    if (!wifiCompatible())
        return false;
    const int gpioChannels = gpioInputCount();
    int localChannels = gpioChannels;
#ifdef WMI2C_ADS1015
    localChannels = localInputCount();
#endif
    if (localChannels > 0) {
        for (int ch = 0; ch < gpioChannels; ++ch) {
            const int8_t pin = GPIO_PIN_ADC_INPUTS[ch];
            if (isAnalogPin(pin)) {
                pinMode(pin, INPUT);
            } else {
                pinMode(pin, INPUT_PULLUP);
            }
        }
#ifdef WMI2C_ADS1015
        for (int ch = gpioChannels; ch < localChannels; ++ch)
            ChannelData[ch] = WmI2cInputs::analogFallback(ch - gpioChannels);
#endif
        applyRemoteFallback();

#if defined(PLATFORM_ESP32)
        analogReadResolution(12);
        int atten = hardware_int(HARDWARE_vbat_atten);
        if (atten != -1) {
            DBGLN("atten: %d", atten);
            const bool useCal = atten > ADC_11db;
            if (useCal) {
                atten -= (ADC_11db + 1);
                DBGLN("usecal atten: %d", atten);
                static esp_adc_cal_characteristics_t cx;
                const int sourcePin = hardware_pin(HARDWARE_vbat);
                const int8_t channel = digitalPinToAnalogChannel(sourcePin);
                const adc_unit_t unit = (channel > (SOC_ADC_MAX_CHANNEL_NUM - 1)) ? ADC_UNIT_2 : ADC_UNIT_1;
                esp_adc_cal_characterize(unit, (adc_atten_t)atten, ADC_WIDTH_BIT_12, 3300, &cx);
            }
            analogSetPinAttenuation(hardware_pin(HARDWARE_vbat), (adc_attenuation_t)atten);
        }
#endif
        {
            const int gaugePin = hardware_pin(HARDWARE_gauge_pwm);
            if (gaugePin != UNDEF_PIN) {
                gauge.channel = PWM.allocate(gaugePin, 10000);
                DBGLN("GaugeChannel: %u / %u", gauge.channel, gaugePin);
                PWM.setDuty(gauge.channel, 100);
            }
        }
        return true;
    }
    return false;
}

void WmAnalog::sample(bool initial)
{
    if (!wifiCompatible())
        return;
    const int maxAdcChannels = gpioInputCount();
    const float f = analogFilterCenti / 100.0f;
    for (int ch = 0; ch < maxAdcChannels; ++ch) {
        const int8_t pin = GPIO_PIN_ADC_INPUTS[ch];
        if (isAnalogPin(pin)) {
            analogReadings[ch] = initial ? analogRead(pin) :
                f * analogReadings[ch] + (1.0 - f) * analogRead(pin);
        }
    }
#ifdef WMI2C_ADS1015
    const int localChannels = localInputCount();
    for (int ch = maxAdcChannels; ch < localChannels; ++ch) {
        const int index = ch - maxAdcChannels;
        uint16_t raw;
        if (!WmI2cInputs::readAnalog(index, raw)) {
            adsFresh[ch] = false;
            ChannelData[ch] = WmI2cInputs::analogFallback(index);
            continue;
        }
        analogReadings[ch] = (initial || !adsFresh[ch]) ? raw :
            f * analogReadings[ch] + (1.0f - f) * raw;
        adsFresh[ch] = true;
    }
#endif
    const uint32_t vbat = analogRead(hardware_pin(HARDWARE_vbat));
    static MedianAvgFilter<uint16_t, 5> smooth;
    static uint32_t vbatMillis;
    if (smooth.add(vbat) == 0) {
        vbatMillis = adcToMilliVolts(smooth.calc());
    }
    if (calibState.counter > 0) {
        --calibState.counter;
        int calibrationChannels = maxAdcChannels;
#ifdef WMI2C_ADS1015
        calibrationChannels = localChannels;
#endif
        for (int ch = 0; ch < calibrationChannels; ++ch) {
#ifdef WMI2C_ADS1015
            if (ch >= maxAdcChannels && (!adsFresh[ch] || !(adsCalibrating & (1U << ch))))
                continue;
#endif
            const uint16_t chValue = analogReadings[ch];
            tx_config_t::analog_calibration_t::chan_calib c = config.GetCalibration(ch);
            if (chValue > c.max) {
                c.max = chValue;
                config.SetCalibration(ch, c, false);
                calibState.counter = CALIBRATION_TIMEOUT_MS / ADC_READING_PERIOD_MS;
            }
            if (chValue < c.min) {
                c.min = chValue;
                config.SetCalibration(ch, c, false);
                calibState.counter = CALIBRATION_TIMEOUT_MS / ADC_READING_PERIOD_MS;
            }
        }
        if (calibState.counter == 0) {
            config.SetVBatCalib(vbatMillis);
            config.event(EVENT_CONFIG_CALIBRATION_CHANGED);
        }
    }
    else {
        // Supply voltage compensation applies only when both values are known.
        const uint32_t vbatCalib = config.GetVBatCalib();
        const float vbatComp = ((vbatCalib > 0) && (vbatMillis > 0)) ? (1.0f * vbatCalib) / vbatMillis : 1.0f;
        // Only the ADC channels: the others belong to the handset.
        for (int ch = 0; ch < maxAdcChannels; ++ch) {
            const int8_t pin = GPIO_PIN_ADC_INPUTS[ch];
            if (isAnalogPin(pin)) {
                ChannelData[ch] = analogToCrsf(ch, (vbatComp * analogReadings[ch]));
            }
            else {
                if (digitalRead(pin) == HIGH) {
                    ChannelData[ch] = CRSF_CHANNEL_VALUE_STD_MAX;
                }
                else {
                    ChannelData[ch] = CRSF_CHANNEL_VALUE_STD_MIN;
                }
            }
        }
#ifdef WMI2C_ADS1015
        for (int ch = maxAdcChannels; ch < localChannels; ++ch)
            if (adsFresh[ch])
                ChannelData[ch] = analogToCrsf(ch, analogReadings[ch]);
#endif
        if (gauge.channel >= 0) {
            const int gaugeD = vbatMillis - gauge.lowMillis;
            if (gaugeD <= 0) {
                PWM.setDuty(gauge.channel, 0);
            }
            else {
                const int gd = std::max(1, (gauge.highMillis - gauge.lowMillis));
                gauge.duty = std::min(gauge.scale, (gaugeD * gauge.scale) / gd);
                PWM.setDuty(gauge.channel, gauge.duty);
            }
        }
    }
}
#endif
