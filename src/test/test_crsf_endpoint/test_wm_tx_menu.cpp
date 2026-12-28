#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1
#define WMI2C_PCAL8 1

#include "unity.h"
#include "CRSFParameters.h"
#include "../../lib/ADC/WmI2cInputs.h"
#include <vector>
#if defined(WMESPNOW)
#include "WmTxEspNow.h"
WmTxBridge::StartupSelection WmTxEspNow::startup;
std::atomic<bool> WmTxEspNow::analogReady{false};
#endif

static uint16_t deadband, filter, gaugeMin, gaugeMax, gaugeScale;
static bool calibrating;
static void menuStartCalibration() { calibrating = true; }
static bool menuCalibrationRunning() { return calibrating; }
static void menuSetDeadband(uint16_t v) { deadband = v; }
static void menuSetFilter(uint16_t v) { filter = v; }
static void menuSetGaugeMin(uint16_t v) { gaugeMin = v; }
static void menuSetGaugeMax(uint16_t v) { gaugeMax = v; }
static void menuSetGaugeScale(uint16_t v) { gaugeScale = v; }

static std::vector<WmI2cInputs::DeviceStatus> devices;

bool WmI2cInputs::deviceStatus(uint8_t index, DeviceStatus &status)
{
    if (index >= devices.size())
        return false;
    status = devices[index];
    return true;
}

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

    void registerParameter(void *definition, const parameterHandlerCallback &callback = nullptr, uint8_t parent = 0)
    {
        auto *item = static_cast<propertiesCommon *>(definition);
        item->id = entries.size() + 1;
        entries.push_back({item, callback, parent});
    }
    void sendCommandResponse(commandParameter *, commandStep_e step, const char *) { response = step; }
    void registerWmAnalogParameters();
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
    TEST_ASSERT_EQUAL_UINT(7, endpoint.entries.size());
    for (unsigned i = 0; i < endpoint.entries.size(); ++i) {
        TEST_ASSERT_EQUAL_STRING(names[i], endpoint.entries[i].item->name);
        TEST_ASSERT_EQUAL_UINT8(i == 0 ? 0 : endpoint.entries[0].item->id, endpoint.entries[i].parent);
    }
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
    command.callback(command.item, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsAskConfirm, endpoint.response);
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

    for (unsigned i = 2; i < endpoint.entries.size(); ++i)
        endpoint.entries[i].callback(endpoint.entries[i].item, 7);
    TEST_ASSERT_EQUAL_UINT16(7, deadband);
    TEST_ASSERT_EQUAL_UINT16(7, filter);
    TEST_ASSERT_EQUAL_UINT16(700, gaugeMin);
    TEST_ASSERT_EQUAL_UINT16(700, gaugeMax);
    TEST_ASSERT_EQUAL_UINT16(28, gaugeScale);
}

void wmTxI2cStatusMenuReportsConfiguredDevices()
{
    using namespace WmI2cInputs;
    devices = {{DeviceType::Ads1015, 0x48, DeviceState::Checking},
               {DeviceType::Pcal8, 0x20, DeviceState::NoResponse}};
    WmMenuFixture endpoint;
    endpoint.registerWmAnalogParameters();
    TEST_ASSERT_EQUAL_UINT(10, endpoint.entries.size());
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

    devices[0].state = DeviceState::Lost;
    devices[1].state = DeviceState::Inactive;
    endpoint.refreshWmI2cStatus(ads.item->id);
    TEST_ASSERT_EQUAL_STRING("Lost", adsValue->value);
    TEST_ASSERT_EQUAL_STRING("No response", pcalValue->value);
    endpoint.refreshWmI2cStatus(pcal.item->id);
    TEST_ASSERT_EQUAL_STRING("Local inputs inactive", pcalValue->value);
    devices[0].state = DeviceState::Online;
    endpoint.refreshWmI2cStatus(ads.item->id);
    TEST_ASSERT_EQUAL_STRING("OK", adsValue->value);
    devices.clear();
}
