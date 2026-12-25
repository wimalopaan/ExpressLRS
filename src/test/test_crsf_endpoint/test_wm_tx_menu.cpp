#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1

#include "unity.h"
#include "CRSFParameters.h"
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
