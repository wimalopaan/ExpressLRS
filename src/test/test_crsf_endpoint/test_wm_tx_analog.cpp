#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1
#define WMI2C_ADS1015 1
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
#include "../../lib/ADC/WmI2cInputValues.h"

namespace
{
const int8_t analogPins[] = {A0, 4};
int analogValue = 1000;
int voltageValue = 7000;
int digitalValue = HIGH;
int modes[2];
int gaugeDuty = -1;
unsigned gaugeWrites;
uint8_t externalCount;
bool externalFresh;
uint16_t externalValue;
}

namespace WmI2cInputs
{
uint8_t analogCount() { return externalCount; }
bool readAnalog(uint8_t, uint16_t &value)
{
    value = externalValue;
    return externalFresh;
}
uint16_t analogFallback(uint8_t) { return CRSF_CHANNEL_VALUE_STD_MIN; }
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
    externalCount = 0;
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

void wmTxI2cAnalogReservesChannelAndUsesFallback()
{
    externalCount = 1;
    externalFresh = false;
    auto &calibration = mockAnalogConfig.calibration.channels[2];
    calibration.min = 200;
    calibration.mid = 1000;
    calibration.max = 1800;
    mockAnalogConfig.SetVBatCalib(14000);
    TEST_ASSERT_TRUE(WmAnalog::start());
    TEST_ASSERT_EQUAL_UINT8(3, WmAnalog::localInputCount());
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MIN, ChannelData[2]);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID, ChannelData[3]);

    externalFresh = true;
    externalValue = WmI2cInputs::adsValue(0x3e80);
    setAnalogFilter(99);
    WmAnalog::sample();
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID, ChannelData[2]);

    externalFresh = false;
    WmAnalog::sample();
    TEST_ASSERT_EQUAL_UINT8(3, WmAnalog::localInputCount());
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MIN, ChannelData[2]);
    externalFresh = true;
    externalValue = WmI2cInputs::adsValue(0x7080);
    WmAnalog::sample();
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MAX, ChannelData[2]);
}

void wmTxI2cSwitchDebouncesAndPreservesThreePositions()
{
    WmI2cInputs::SwitchInput input;
    input.observe(true, false, 10);
    input.observe(true, false, 20);
    TEST_ASSERT_FALSE(input.sample.fresh(20));
    input.observe(false, true, 30);
    input.observe(true, false, 40);
    input.observe(true, false, 50);
    input.observe(true, false, 60);
    TEST_ASSERT_TRUE(input.sample.fresh(60));
    TEST_ASSERT_EQUAL_UINT16(0, input.sample.value);
    input.observe(false, false, 70);
    input.observe(false, false, 80);
    input.observe(false, false, 90);
    TEST_ASSERT_EQUAL_UINT16(1, input.sample.value);
    input.observe(true, true, 100);
    input.observe(true, true, 110);
    input.observe(true, true, 120);
    TEST_ASSERT_EQUAL_UINT16(2, input.sample.value);
    input.observe(false, true, 210);
    TEST_ASSERT_FALSE(input.sample.fresh(220));
    input.observe(true, true, 230);
    TEST_ASSERT_FALSE(input.sample.fresh(230));
}

void wmTxI2cSwitchEncodesSet4AndSet4m()
{
    const WmI2cInputs::SwitchGroup groups[] = {{240, 0x8009}, {241, 0x0102}};
    uint8_t payload[9];
    const uint8_t set4[] = {CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET4, 240, 0x80, 0x09};
    TEST_ASSERT_EQUAL_UINT8(sizeof(set4), WmI2cInputs::encodeSwitchPayload(payload, groups, 1));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(set4, payload, sizeof(set4));
    const uint8_t set4m[] = {CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET4M, 2, 240, 0x80, 0x09, 241, 1, 2};
    TEST_ASSERT_EQUAL_UINT8(sizeof(set4m), WmI2cInputs::encodeSwitchPayload(payload, groups, 2));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(set4m, payload, sizeof(set4m));
}

void wmTxI2cHealthTracksReadsAndRecovery()
{
    using namespace WmI2cInputs;
    DeviceHealth health;
    TEST_ASSERT_EQUAL_UINT8(uint8_t(DeviceState::Checking), uint8_t(health.state(0)));
    health.failed = true;
    TEST_ASSERT_EQUAL_UINT8(uint8_t(DeviceState::NoResponse), uint8_t(health.state(50)));
    health.readOk(UINT32_MAX - 50);
    TEST_ASSERT_EQUAL_UINT8(uint8_t(DeviceState::Online), uint8_t(health.state(30)));
    TEST_ASSERT_EQUAL_UINT8(uint8_t(DeviceState::Lost), uint8_t(health.state(50)));
    health.readOk(60);
    TEST_ASSERT_EQUAL_UINT8(uint8_t(DeviceState::Online), uint8_t(health.state(60)));
}

void wmTxI2cSwitchAcceptsPcal8AddressRanges()
{
    for (int address : {0x20, 0x21, 0x22, 0x27, 0x38, 0x3f, 0x70, 0x73})
        TEST_ASSERT_TRUE(WmI2cInputs::isPcal8Address(address));
    for (int address : {0x1f, 0x28, 0x37, 0x40, 0x48, 0x6f, 0x74, 0xa0})
        TEST_ASSERT_FALSE(WmI2cInputs::isPcal8Address(address));
}
