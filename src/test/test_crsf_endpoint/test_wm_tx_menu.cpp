#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1
#define WMI2C_PCAL8 1
#define WM_I2C_DIAGNOSTICS 1

#include "unity.h"
#include "CRSFParameters.h"
#include "WmI2cDiagnostics.h"
#include "../../lib/ADC/WmI2cInputs.h"
#include <string>
#include <vector>
#if defined(WMESPNOW)
#include "WmTxEspNow.h"
WmTxBridge::StartupSelection WmTxEspNow::startup;
std::atomic<bool> WmTxEspNow::analogReady{false};
#endif

static uint16_t deadband, filter, gaugeMin, gaugeMax, gaugeScale;
static bool calibrating;
static bool allowCalibration = true;
static void menuStartCalibration() { calibrating = allowCalibration; }
static bool menuCalibrationRunning() { return calibrating; }
static void menuSetDeadband(uint16_t v) { deadband = v; }
static void menuSetFilter(uint16_t v) { filter = v; }
static void menuSetGaugeMin(uint16_t v) { gaugeMin = v; }
static void menuSetGaugeMax(uint16_t v) { gaugeMax = v; }
static void menuSetGaugeScale(uint16_t v) { gaugeScale = v; }

static std::vector<WmI2cInputs::DeviceStatus> devices;
static WmI2cInputs::ScanStatus scan;

bool WmI2cInputs::deviceStatus(uint8_t index, DeviceStatus &status)
{
    if (index >= devices.size())
        return false;
    status = devices[index];
    return true;
}

void WmI2cInputs::startScan() { scan = {ScanState::Running, 0, 0, 0, 0}; }
void WmI2cInputs::cancelScan() { scan.state = ScanState::Canceled; }
WmI2cInputs::ScanStatus WmI2cInputs::scanStatus() { return scan; }

class WmMenuFixture
{
public:
    struct Entry {
        propertiesCommon *item;
        parameterHandlerCallback callback;
        uint8_t parent;
    };
    std::vector<Entry> entries;
    commandStep_e response = lcsIdle;
    std::string message;

    void registerParameter(void *definition, const parameterHandlerCallback &callback = nullptr, uint8_t parent = 0)
    {
        auto *item = static_cast<propertiesCommon *>(definition);
        item->id = entries.size() + 1;
        entries.push_back({item, callback, parent});
    }
    void sendCommandResponse(commandParameter *, commandStep_e step, const char *text) { response = step; message = text; }
    void registerWmAnalogParameters();
    void registerWmInputConfigParameters(uint8_t) {}
    void refreshWmI2cStatus(uint8_t parameterId);
};

#define TX_MODULE_ENDPOINT_H
#define TXModuleEndpoint WmMenuFixture
#define startInputCalibration menuStartCalibration
#define isInputCalbrationRunning menuCalibrationRunning
#define setAnalogDeadband menuSetDeadband
#define setAnalogFilter menuSetFilter
#define setGaugeMin menuSetGaugeMin
#define setGaugeMax menuSetGaugeMax
#define setGaugeScale menuSetGaugeScale
#include "../../lib/tx-crsf/WmTxAnalogParameters.cpp"

void wmTxAnalogMenuKeepsOrderAndCallbacks()
{
    devices.clear();
    WmMenuFixture endpoint;
    endpoint.registerWmAnalogParameters();
    const char *names[] = {"Analog Inputs / Gauge", "Start calibration", "Analog Deadband",
                           "Analog Filter", "Gauge min", "Gauge max", "Gauge scale"};
    TEST_ASSERT_EQUAL_UINT(16, endpoint.entries.size());
    for (unsigned i = 0; i < 7; ++i) {
        TEST_ASSERT_EQUAL_STRING(names[i], endpoint.entries[i].item->name);
        TEST_ASSERT_EQUAL_UINT8(i == 0 ? 0 : endpoint.entries[0].item->id, endpoint.entries[i].parent);
    }
    TEST_ASSERT_EQUAL_STRING("I2C Status", endpoint.entries[7].item->name);
    TEST_ASSERT_EQUAL_STRING("I2C scan", endpoint.entries[8].item->name);
    TEST_ASSERT_EQUAL_STRING("ACK addresses", endpoint.entries[9].item->name);
    auto &command = endpoint.entries[1];
    calibrating = false;
#if defined(WMESPNOW)
    WmTxEspNow::startup.begin(true, 0);
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_FALSE(calibrating);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    TEST_ASSERT_TRUE(WmTxEspNow::startup.acceptWireless(1));
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_FALSE(calibrating);
    WmTxEspNow::startup.begin(false, 0);
#endif
    WmAnalogArming::setPolicy(WmAnalogArming::Policy::Remote);
    WmAnalogArming::wirelessState().invalidate();
    WmAnalogArming::serialState().observe(true, millis());
    command.callback(command.item, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    TEST_ASSERT_EQUAL_STRING("Disarm active CRSF input", endpoint.message.c_str());
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_FALSE(calibrating);
    WmAnalogArming::serialState().observe(false, millis());
    WmAnalog::readyFlag.store(false);
    command.callback(command.item, lcsClick);
    TEST_ASSERT_EQUAL_STRING("Calibration unavailable", endpoint.message.c_str());
    WmAnalog::readyFlag.store(true);
    InBindingMode = true;
    command.callback(command.item, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    InBindingMode = false;
    connectionState = wifiUpdate;
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_STRING("Calibration unavailable", endpoint.message.c_str());
    connectionState = disconnected;
    allowCalibration = false;
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    TEST_ASSERT_EQUAL_STRING("Calibration unavailable", endpoint.message.c_str());
    allowCalibration = true;
    command.callback(command.item, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsAskConfirm, endpoint.response);
    WmAnalogArming::serialState().observe(true, millis());
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    TEST_ASSERT_FALSE(calibrating);
    WmAnalogArming::serialState().observe(false, millis());
    command.callback(command.item, lcsConfirmed);
    TEST_ASSERT_TRUE(calibrating);
    TEST_ASSERT_EQUAL_INT(lcsExecuting, endpoint.response);
    command.callback(command.item, lcsQuery);
    TEST_ASSERT_EQUAL_INT(lcsExecuting, endpoint.response);
    calibrating = false;
    command.callback(command.item, lcsQuery);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    command.callback(command.item, lcsCancel);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    WmAnalog::readyFlag.store(false);

    for (unsigned i = 2; i < 7; ++i)
        endpoint.entries[i].callback(endpoint.entries[i].item, 7);
    TEST_ASSERT_EQUAL_UINT16(7, deadband);
    TEST_ASSERT_EQUAL_UINT16(7, filter);
    TEST_ASSERT_EQUAL_UINT16(700, gaugeMin);
    TEST_ASSERT_EQUAL_UINT16(700, gaugeMax);
    TEST_ASSERT_EQUAL_UINT16(28, gaugeScale);

    auto &autoArm = endpoint.entries[12];
    auto &fallbackFolder = endpoint.entries[13];
    auto &channel = endpoint.entries[14];
    auto &fallback = endpoint.entries[15];
    TEST_ASSERT_EQUAL_STRING("Auto-Arm", autoArm.item->name);
    TEST_ASSERT_EQUAL_STRING("Remote loss", fallbackFolder.item->name);
    TEST_ASSERT_EQUAL_UINT8(fallbackFolder.item->id, channel.parent);
    TEST_ASSERT_EQUAL_UINT8(fallbackFolder.item->id, fallback.parent);
    WmAnalogArming::setPolicy(WmAnalogArming::Policy::Remote);
    WmAnalogArming::serialState().invalidate();
    WmAnalogArming::wirelessState().invalidate();
    autoArm.callback(autoArm.item, 0);
    TEST_ASSERT_FALSE(config.GetAutoArm());
    WmAnalogArming::serialState().observe(true, millis());
    autoArm.callback(autoArm.item, 0);
    TEST_ASSERT_FALSE(config.GetAutoArm());
    channel.callback(channel.item, 3);
    fallback.callback(fallback.item, CRSF_CHANNEL_VALUE_STD_MAX);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MIN, config.GetRemoteLossFallback(2));
    WmAnalogArming::serialState().observe(false, millis());
    autoArm.callback(autoArm.item, 0);
    TEST_ASSERT_TRUE(config.GetAutoArm());
    autoArm.callback(autoArm.item, 2);
    TEST_ASSERT_TRUE(config.GetAutoArm());
    autoArm.callback(autoArm.item, 1);
    TEST_ASSERT_FALSE(config.GetAutoArm());
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MIN, be16toh(luaRemoteLossValue.properties.u.value));
    fallback.callback(fallback.item, CRSF_CHANNEL_VALUE_STD_MAX);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MAX, config.GetRemoteLossFallback(2));
    fallback.callback(fallback.item, 0);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MAX, config.GetRemoteLossFallback(2));
    channel.callback(channel.item, 0);
    TEST_ASSERT_EQUAL_UINT8(3, luaRemoteLossChannel.properties.u.value);
    config.SetAutoArm(true);
    config.SetRemoteLossFallback(2, 1234);
    refreshWmSafetyParameters();
    TEST_ASSERT_EQUAL_UINT8(0, luaAutoArm.value);
    TEST_ASSERT_EQUAL_UINT16(1234, be16toh(luaRemoteLossValue.properties.u.value));
    config.SetAutoArm(false);
    config.SetRemoteLossFallback(2, CRSF_CHANNEL_VALUE_STD_MIN);
}

void wmTxI2cStatusMenuReportsConfiguredDevices()
{
    using namespace WmI2cInputs;
    devices = {{DeviceType::Ads1015, 0x48, DeviceState::Checking},
               {DeviceType::Pcal8, 0x20, DeviceState::NoResponse}};
    WmMenuFixture endpoint;
    endpoint.registerWmAnalogParameters();
    scan = {};
    TEST_ASSERT_EQUAL_UINT(18, endpoint.entries.size());
    auto &folder = endpoint.entries[7];
    auto &ads = endpoint.entries[8];
    auto &pcal = endpoint.entries[9];
    TEST_ASSERT_EQUAL_STRING("I2C Status", folder.item->name);
    TEST_ASSERT_EQUAL_UINT8(endpoint.entries[0].item->id, folder.parent);
    TEST_ASSERT_EQUAL_UINT8(folder.item->id, ads.parent);
    TEST_ASSERT_EQUAL_UINT8(folder.item->id, pcal.parent);
    TEST_ASSERT_EQUAL_STRING("ADS1015 0x48", ads.item->name);
    TEST_ASSERT_EQUAL_STRING("PCAL 0x20", pcal.item->name);
    TEST_ASSERT_EQUAL_UINT8(CRSF_INFO, ads.item->type);
    TEST_ASSERT_FALSE(bool(ads.callback));
    auto adsValue = reinterpret_cast<stringParameter *>(ads.item);
    auto pcalValue = reinterpret_cast<stringParameter *>(pcal.item);
    TEST_ASSERT_EQUAL_STRING("Checking", adsValue->value);
    TEST_ASSERT_EQUAL_STRING("No response", pcalValue->value);
    auto &scanCommand = endpoint.entries[10];
    auto &scanResult = endpoint.entries[11];
    TEST_ASSERT_EQUAL_STRING("I2C scan", scanCommand.item->name);
    TEST_ASSERT_EQUAL_STRING("ACK addresses", scanResult.item->name);
    TEST_ASSERT_EQUAL_UINT8(folder.item->id, scanCommand.parent);
    TEST_ASSERT_EQUAL_UINT8(folder.item->id, scanResult.parent);
    endpoint.refreshWmI2cStatus(scanResult.item->id);
    auto scanValue = reinterpret_cast<stringParameter *>(scanResult.item);
    TEST_ASSERT_EQUAL_STRING("Not scanned", scanValue->value);
    scanCommand.callback(scanCommand.item, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsExecuting, endpoint.response);
    scan = {ScanState::Running, (1UL << 0) | (1UL << 16), 17, 0, 0};
    endpoint.refreshWmI2cStatus(scanResult.item->id);
    TEST_ASSERT_EQUAL_STRING("Scanning 17/24 ACK: 20 48", scanValue->value);
    scan.state = ScanState::Complete;
    scan.acknowledged |= 1UL << 20;
    scanCommand.callback(scanCommand.item, lcsQuery);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    TEST_ASSERT_EQUAL_STRING("See ACK addresses", endpoint.message.c_str());
    endpoint.refreshWmI2cStatus(scanResult.item->id);
    TEST_ASSERT_EQUAL_STRING("Complete ACK: 20 48 70", scanValue->value);
    scan = {ScanState::Error, 1, 2, 0x21, 5};
    endpoint.refreshWmI2cStatus(scanResult.item->id);
    TEST_ASSERT_EQUAL_STRING("Error 5 @21 partial ACK: 20", scanValue->value);
    scan = {ScanState::Complete, 0xffffff, 24, 0, 0};
    endpoint.refreshWmI2cStatus(scanResult.item->id);
    TEST_ASSERT_EQUAL_STRING("Complete ACK: 20 21 22 23 24 25 26 27 38 39 3A 3B 3C 3D 3E 3F 48 49 4A 4B 70 71 72 73", scanValue->value);
    scanCommand.callback(scanCommand.item, lcsClick);
    scanCommand.callback(scanCommand.item, lcsCancel);
    TEST_ASSERT_EQUAL_INT(lcsIdle, endpoint.response);
    TEST_ASSERT_EQUAL_INT(int(ScanState::Canceled), int(scan.state));

    auto &diagnostics = endpoint.entries[12];
    TEST_ASSERT_EQUAL_STRING("I2C/UART diag", diagnostics.item->name);
    TEST_ASSERT_EQUAL_UINT8(folder.item->id, diagnostics.parent);
    WmI2cDiagnostics::counters() = {};
    WmI2cDiagnostics::recordI2c(1250, true, 0x20, 0x00, 'R', 0, 1, 1);
    WmI2cDiagnostics::recordI2c(300, false, 0x21, 0x43, 'W', 2, -1, 0);
    WmI2cDiagnostics::recordUartPending(20);
    WmI2cDiagnostics::recordUartPending(8);
    WmI2cDiagnostics::counters().uartCrcErrors = 3;
    WmI2cDiagnostics::counters().uartWatchdogs = 2;
    endpoint.refreshWmI2cStatus(diagnostics.item->id);
    auto diagValue = reinterpret_cast<stringParameter *>(diagnostics.item);
    TEST_ASSERT_EQUAL_STRING("us:1250 err:1 crc:3 wdt:2 rx:20", diagValue->value);
    auto &slow = endpoint.entries[13];
    TEST_ASSERT_EQUAL_STRING("I2C slowest", slow.item->name);
    TEST_ASSERT_EQUAL_UINT8(folder.item->id, slow.parent);
    endpoint.refreshWmI2cStatus(slow.item->id);
    auto slowValue = reinterpret_cast<stringParameter *>(slow.item);
    TEST_ASSERT_EQUAL_STRING("us:1250 R a:20 reg:00 tx:0 rx:1/1", slowValue->value);
    WmI2cDiagnostics::recordI2c(2000, false, 0x20, 0x44, 'S', 5, -1, 1);
    endpoint.refreshWmI2cStatus(slow.item->id);
    TEST_ASSERT_EQUAL_STRING("us:2000 S a:20 reg:44 tx:5 rx:-1/1", slowValue->value);

    devices[0].state = DeviceState::Lost;
    devices[1].state = DeviceState::Inactive;
    endpoint.refreshWmI2cStatus(ads.item->id);
    TEST_ASSERT_EQUAL_STRING("Lost", adsValue->value);
    TEST_ASSERT_EQUAL_STRING("No response", pcalValue->value);
    endpoint.refreshWmI2cStatus(pcal.item->id);
    TEST_ASSERT_EQUAL_STRING("Local inputs inactive", pcalValue->value);
    devices[1].state = DeviceState::Online;
    devices[1].switchMask = 0xff;
    devices[1].fallbackMask = 0xfc;
    devices[1].fallbackConflictMask = 1 << 7;
    devices[1].switchValues[0] = 0;
    devices[1].switchValues[1] = 2;
    devices[1].switchValues[3] = 1;
    endpoint.refreshWmI2cStatus(pcal.item->id);
    TEST_ASSERT_EQUAL_STRING("OK P0:0 P1:2 P2:F0 P3:F1 P4:F0 P5:F0 P6:F0 P7:F?", pcalValue->value);
    devices[1].state = DeviceState::Inactive;
    endpoint.refreshWmI2cStatus(pcal.item->id);
    TEST_ASSERT_EQUAL_STRING("Local inputs inactive P0:0 P1:2 P2:F0 P3:F1 P4:F0 P5:F0 P6:F0 P7:F?", pcalValue->value);
    devices[1].switchMask = (1 << 0) | (1 << 3);
    endpoint.refreshWmI2cStatus(pcal.item->id);
    TEST_ASSERT_EQUAL_STRING("Local inputs inactive P0:0 P3:F1", pcalValue->value);
    devices[0].state = DeviceState::Online;
    endpoint.refreshWmI2cStatus(ads.item->id);
    TEST_ASSERT_EQUAL_STRING("OK", adsValue->value);
    devices.clear();
}
