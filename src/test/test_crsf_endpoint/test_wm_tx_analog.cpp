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
#include "CRSFRouter.h"
#include "../../lib/ADC/WmI2cInputValues.h"
#include "../../lib/ADC/WmI2cRead.h"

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
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MIN, ChannelData[2]);

    setAnalogFilter(0);
    WmAnalog::sample();
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MAX, ChannelData[1]);
    WmAnalog::setReady();
    WmAnalogArming::setPolicy(WmAnalogArming::Policy::Remote);
    WmAnalogArming::serialState().observe(false, millis());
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

    WmI2cInputs::DeviceStatus status{};
    WmI2cInputs::recordSwitchStatus(status, 3, input.sample, 1, 230);
    TEST_ASSERT_EQUAL_HEX8(1 << 3, status.switchMask);
    TEST_ASSERT_EQUAL_HEX8(1 << 3, status.fallbackMask);
    TEST_ASSERT_EQUAL_UINT8(1, status.switchValues[3]);
    TEST_ASSERT_EQUAL_UINT8(1, WmI2cInputs::switchValue(input.sample, 1, 230));
    WmI2cInputs::recordSwitchStatus(status, 3, input.sample, 2, 230);
    TEST_ASSERT_EQUAL_HEX8(1 << 3, status.fallbackConflictMask);

    input.sample.update(2, 240);
    status = {};
    WmI2cInputs::recordSwitchStatus(status, 3, input.sample, 1, 240);
    WmI2cInputs::recordSwitchStatus(status, 3, input.sample, 2, 240);
    TEST_ASSERT_EQUAL_HEX8(1 << 3, status.switchMask);
    TEST_ASSERT_EQUAL_UINT8(0, status.fallbackMask);
    TEST_ASSERT_EQUAL_UINT8(0, status.fallbackConflictMask);
    TEST_ASSERT_EQUAL_UINT8(2, status.switchValues[3]);
    TEST_ASSERT_EQUAL_UINT8(2, WmI2cInputs::switchValue(input.sample, 1, 240));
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

void wmTxI2cSwitchSplitsPositionsAndFallback()
{
    using namespace WmI2cInputs;
    for (uint8_t value = 0; value <= 2; ++value)
        TEST_ASSERT_EQUAL_UINT16(value, switchOutputValue(value, WmInputConfig::SingleOutput));
    TEST_ASSERT_EQUAL_UINT16(0, switchOutputValue(0, WmInputConfig::TwoOutputs));
    TEST_ASSERT_EQUAL_UINT16(1, switchOutputValue(1, WmInputConfig::TwoOutputs));
    TEST_ASSERT_EQUAL_UINT16(4, switchOutputValue(2, WmInputConfig::TwoOutputs));
    Sample sample;
    TEST_ASSERT_EQUAL_UINT16(0, switchOutputValue(switchValue(sample, 0, 50), WmInputConfig::TwoOutputs));
    TEST_ASSERT_EQUAL_UINT16(4, switchOutputValue(switchValue(sample, 2, 50), WmInputConfig::TwoOutputs));
    sample.update(1, 50);
    TEST_ASSERT_EQUAL_UINT16(1, switchOutputValue(switchValue(sample, 2, 50), WmInputConfig::TwoOutputs));
    TEST_ASSERT_EQUAL_UINT16(4, switchOutputValue(switchValue(sample, 2, 500), WmInputConfig::TwoOutputs));
}

void createPcalSwitchTestFrame(CRSFRouter &router, uint8_t *bytes, uint8_t count)
{
    const WmI2cInputs::SwitchGroup groups[] = {{0, 1}, {1, 2}};
    WmI2cInputs::encodeSwitchFrame(router, bytes, groups, count);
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

void wmTxI2cReadUsesSelectedStopAndReportsFailures()
{
    struct MockWire
    {
        uint8_t address = 0;
        uint8_t reg = 0;
        uint8_t txResult = 0;
        int available = 2;
        int reads = 0;
        int requests = 0;
        bool stopped = false;
        void beginTransmission(uint8_t value) { address = value; }
        void write(uint8_t value) { reg = value; }
        uint8_t endTransmission(bool stop) { stopped = stop; return txResult; }
        int requestFrom(uint8_t value, uint8_t) { address = value; ++requests; return available; }
        int read() { return reads++ == 0 ? 0x12 : 0x34; }
    } wire;
    using namespace WmI2cInputs;
    TEST_ASSERT_FALSE(stopForPcalRead(0x20, false));
    TEST_ASSERT_TRUE(stopForPcalRead(0x20, true));
    TEST_ASSERT_TRUE(stopForPcalRead(0x21, true));
    TEST_ASSERT_FALSE(stopForPcalRead(0x48, true));

    uint16_t value = 0;
    auto result = readRegisterValue(wire, 0x20, 0x44, 2, false, value);
    TEST_ASSERT_TRUE(result.ok);
    TEST_ASSERT_FALSE(wire.stopped);
    TEST_ASSERT_EQUAL_HEX8(0x20, wire.address);
    TEST_ASSERT_EQUAL_HEX8(0x44, wire.reg);
    TEST_ASSERT_EQUAL_HEX16(0x1234, value);

    wire.reads = 0;
    wire.available = 1;
    result = readRegisterValue(wire, 0x20, 0x00, 1, true, value);
    TEST_ASSERT_TRUE(result.ok);
    TEST_ASSERT_TRUE(wire.stopped);
    TEST_ASSERT_EQUAL_INT(1, result.received);
    TEST_ASSERT_EQUAL_HEX16(0x12, value);

    wire.txResult = 2;
    const int requests = wire.requests;
    result = readRegisterValue(wire, 0x20, 0x00, 1, true, value);
    TEST_ASSERT_FALSE(result.ok);
    TEST_ASSERT_EQUAL_UINT8(2, result.txResult);
    TEST_ASSERT_EQUAL_INT(-1, result.received);
    TEST_ASSERT_EQUAL_INT(requests, wire.requests);

    wire.txResult = 0;
    wire.available = 0;
    result = readRegisterValue(wire, 0x20, 0x00, 1, false, value);
    TEST_ASSERT_FALSE(result.ok);
    TEST_ASSERT_EQUAL_INT(0, result.received);
    TEST_ASSERT_EQUAL_HEX16(0x12, value);
}

void wmTxI2cScanProbesOnlyOnRequestAndReportsPartialFailures()
{
    using namespace WmI2cInputs;
    struct MockWire
    {
        uint8_t address = 0;
        uint8_t errorAddress = 0;
        unsigned probes = 0;
        void beginTransmission(uint8_t value) { address = value; ++probes; }
        uint8_t endTransmission()
        {
            if (address == errorAddress) return 5;
            return address == 0x20 || address == 0x48 || address == 0x73 ? 0 : 2;
        }
    } wire;
    AddressScan scan;
    scan.poll(wire, true, true, false);
    TEST_ASSERT_EQUAL_UINT(0, wire.probes);
    scan.start(false, true, false);
    TEST_ASSERT_EQUAL_INT(int(ScanState::NoBus), int(scan.status().state));
    scan.start(true, false, false);
    TEST_ASSERT_EQUAL_INT(int(ScanState::Inactive), int(scan.status().state));
    scan.start(true, true, true);
    TEST_ASSERT_EQUAL_INT(int(ScanState::Armed), int(scan.status().state));
    scan.start(true, true, false);
    for (uint8_t i = 0; i < scanAddressCount; ++i)
        scan.poll(wire, true, true, false);
    TEST_ASSERT_EQUAL_UINT(scanAddressCount, wire.probes);
    TEST_ASSERT_EQUAL_INT(int(ScanState::Complete), int(scan.status().state));
    TEST_ASSERT_EQUAL_UINT32((1UL << 0) | (1UL << 16) | (1UL << 23), scan.status().acknowledged);
    scan.poll(wire, true, true, false);
    TEST_ASSERT_EQUAL_UINT(scanAddressCount, wire.probes);

    wire.errorAddress = 0x21;
    scan.start(true, true, false);
    scan.poll(wire, true, true, false);
    scan.poll(wire, true, true, false);
    TEST_ASSERT_EQUAL_INT(int(ScanState::Error), int(scan.status().state));
    TEST_ASSERT_EQUAL_UINT8(2, scan.status().checked);
    TEST_ASSERT_EQUAL_UINT8(0x21, scan.status().errorAddress);
    TEST_ASSERT_EQUAL_UINT8(5, scan.status().errorCode);
    TEST_ASSERT_EQUAL_UINT32(1, scan.status().acknowledged);
    scan.poll(wire, true, true, false);
    TEST_ASSERT_EQUAL_UINT8(2, scan.status().checked);
    scan.start(true, true, false);
    scan.poll(wire, true, true, false);
    scan.poll(wire, true, true, true);
    TEST_ASSERT_EQUAL_INT(int(ScanState::Armed), int(scan.status().state));
    TEST_ASSERT_EQUAL_UINT8(1, scan.status().checked);
    TEST_ASSERT_EQUAL_UINT32(1, scan.status().acknowledged);
    scan.start(true, true, false);
    scan.cancel();
    TEST_ASSERT_EQUAL_INT(int(ScanState::Canceled), int(scan.status().state));
}
