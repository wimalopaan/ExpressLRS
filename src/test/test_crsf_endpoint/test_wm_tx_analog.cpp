#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1
#define GPIO_PIN_ADC_INPUTS_COUNT 2
#define GPIO_PIN_ADC_INPUTS analogPins
#define A0 0
#define INPUT 0
#define INPUT_PULLUP 2
#define HIGH 1

#include "unity.h"
#include "config.h"
#include "PWM.h"
#include "logging.h"

namespace
{
const int8_t analogPins[] = {A0, 4};
int analogValue = 1000;
int voltageValue = 7000;
int digitalValue = HIGH;
int modes[2];
int gaugeDuty = -1;
unsigned gaugeWrites;
}

int hardware_pin(nameType name)
{
    return name == HARDWARE_vbat ? 5 : name == HARDWARE_gauge_pwm ? 6 : UNDEF_PIN;
}
int hardware_int(nameType name)
{
    return name == HARDWARE_vbat_scale ? 10000 : 0;
}
void pinMode(int pin, int mode) { modes[pin == A0 ? 0 : 1] = mode; }
int analogRead(int pin) { return pin == A0 ? analogValue : voltageValue; }
int digitalRead(int) { return digitalValue; }

PWMController PWM;
pwm_channel_t PWMController::allocate(uint8_t, uint32_t, pwm_polarity_t) { return 1; }
void PWMController::setDuty(pwm_channel_t, uint16_t duty) { gaugeDuty = duty; ++gaugeWrites; }

struct AnalogConfigFixture
{
    tx_config_t::analog_calibration_t calibration{};
    uint32_t modified = 0;
    const tx_config_t::analog_calibration_t::chan_calib &GetCalibration(uint8_t ch) const
    {
        return calibration.channels[ch];
    }
    void SetCalibration(uint8_t ch, const tx_config_t::analog_calibration_t::chan_calib &value, bool mark)
    {
        calibration.channels[ch] = value;
        if (mark) modified |= EVENT_CONFIG_CALIBRATION_CHANGED;
    }
    void SetVBatCalib(uint16_t value) { calibration.vbat = value; modified |= EVENT_CONFIG_CALIBRATION_CHANGED; }
    uint16_t GetVBatCalib() const { return calibration.vbat; }
    void event(uint32_t value) { modified |= value; }
} mockAnalogConfig;

#define config mockAnalogConfig
#include "../../lib/ADC/WmAnalog.cpp"
#undef config

void wmTxAnalogPreservesSamplingAndCalibration()
{
    for (auto &ch : ChannelData) ch = 99;
    modes[0] = modes[1] = -1;
    gaugeWrites = 0;
    TEST_ASSERT_TRUE(WmAnalog::initialize());
    TEST_ASSERT_TRUE(WmAnalog::start());
    TEST_ASSERT_EQUAL_INT(INPUT, modes[0]);
    TEST_ASSERT_EQUAL_INT(INPUT_PULLUP, modes[1]);
    TEST_ASSERT_EQUAL_INT(100, gaugeDuty);
    TEST_ASSERT_EQUAL_UINT32(99, ChannelData[0]);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID, ChannelData[2]);

    setAnalogFilter(0);
    WmAnalog::sample();
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MAX, ChannelData[1]);
    startInputCalibration();
    TEST_ASSERT_TRUE(isInputCalbrationRunning());
    TEST_ASSERT_EQUAL_UINT16(1000, mockAnalogConfig.calibration.channels[0].mid);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID, ChannelData[31]);
    analogValue = 500;
    WmAnalog::sample();
    analogValue = 1500;
    WmAnalog::sample();
    for (unsigned i = 0; i < 500; ++i) WmAnalog::sample();
    TEST_ASSERT_FALSE(isInputCalbrationRunning());
    TEST_ASSERT_EQUAL_UINT16(500, mockAnalogConfig.calibration.channels[0].min);
    TEST_ASSERT_EQUAL_UINT16(1500, mockAnalogConfig.calibration.channels[0].max);
    TEST_ASSERT_EQUAL_UINT16(7000, mockAnalogConfig.calibration.vbat);
    TEST_ASSERT_BITS_HIGH(EVENT_CONFIG_CALIBRATION_CHANGED, mockAnalogConfig.modified);

    digitalValue = 0;
    WmAnalog::sample();
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MAX, ChannelData[0]);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MIN, ChannelData[1]);
    TEST_ASSERT_EQUAL_INT(36, gaugeDuty);
    TEST_ASSERT_GREATER_THAN_UINT(1, gaugeWrites);
    setAnalogFilter(99);
    analogValue = 1000;
    WmAnalog::sample(true);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID, ChannelData[0]);
}
