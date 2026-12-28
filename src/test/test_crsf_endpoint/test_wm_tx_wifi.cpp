#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1

#include "unity.h"
#include "CRSFRouter.h"
#include "CRSFHandset.h"
#include "WmAnalogWifi.h"
#include "../../lib/tx-crsf/TXModuleEndpoint.h"

connectionState_e connectionState = disconnected;
bool InBindingMode;
static const CRSFConnector *testSerialConnector;
static bool armBeforeTransition;
commandParameter luaWebUpdate = {{"Enable WiFi", CRSF_COMMAND}, lcsIdle, STR_EMPTYSPACE};

bool CRSFHandset::isSerialConnector(const CRSFConnector *connector)
{
    return connector && connector == testSerialConnector;
}

#if defined(WMESPNOW)
static const CRSFConnector *wirelessConnector;
static bool testBridgeMode;
bool WmTxEspNow::isWirelessConnector(const CRSFConnector *connector)
{
    return connector && connector == wirelessConnector;
}
bool WmTxEspNow::bridgeMode() { return testBridgeMode; }
#endif

void setConnectionState(connectionState_e state) { connectionState = state; }
void setWifiUpdateMode() { setConnectionState(wifiUpdate); }
void scheduleRebootTime(unsigned long) {}

class WmWifiFixture : public CRSFEndpoint
{
public:
    WmWifiFixture() : CRSFEndpoint(CRSF_ADDRESS_CRSF_TRANSMITTER) {}
    void begin();
    bool handleRaw(const CRSFConnector *connector, const crsf_header_t *message) override
    {
        return WmAnalogWifi::requiresCrsfAuthorization() && rejectUntrustedWifiWrite(connector, message);
    }
    void handleMessage(const crsf_header_t *message) override
    {
        const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
        if (message->type == CRSF_FRAMETYPE_PARAMETER_WRITE && message->frame_size >= CRSF_EXT_FRAME_SIZE(1))
            parameterUpdateReq(ext->orig_addr, message->type, ext->payload[0], ext->payload + 1,
                               message->frame_size - CRSF_EXT_FRAME_SIZE(1));
    }
    bool rejectUntrustedWifiWrite(const CRSFConnector *connector, const crsf_header_t *message);
    bool handleWmWifiBle(commandParameter *cmd, uint8_t arg);
    void handleWifiBle(propertiesCommon *item, uint8_t arg);
    void sendCommandResponse(commandParameter *cmd, commandStep_e step, const char *message)
    {
        CRSFEndpoint::sendCommandResponse(cmd, step, message);
        if (armBeforeTransition && step == lcsExecuting)
        {
            auto &state = WmAnalogArming::wirelessSelected() ? WmAnalogArming::wirelessState() : WmAnalogArming::serialState();
            state.observe(true, millis());
        }
    }
};

#define TXModuleEndpoint WmWifiFixture
#include "../../lib/tx-crsf/TXModuleWifi.cpp"
#undef TXModuleEndpoint

void WmWifiFixture::handleWifiBle(propertiesCommon *item, uint8_t arg)
{
    auto *cmd = reinterpret_cast<commandParameter *>(item);
    if (handleWmWifiBle(cmd, arg))
        return;
    switch (arg)
    {
        case lcsClick:
            if (connectionState == connected)
            {
                sendCommandResponse(cmd, lcsAskConfirm, "Enter WiFi Update?");
                return;
            }
            // fall through
        case lcsConfirmed:
            sendCommandResponse(cmd, lcsExecuting, "WiFi Running...");
            setWifiUpdateMode();
            break;
        case lcsCancel:
            sendCommandResponse(cmd, lcsIdle, STR_EMPTYSPACE);
            break;
        default:
            sendCommandResponse(cmd, cmd->step, cmd->info);
            break;
    }
}

void WmWifiFixture::begin()
{
    luaWebUpdate.step = lcsIdle;
    luaWebUpdate.info = STR_EMPTYSPACE;
    registerParameter(&luaWebUpdate, [this](propertiesCommon *item, uint8_t arg) { handleWifiBle(item, arg); });
}

class WifiTestConnector final : public CRSFConnector
{
public:
    unsigned replies = 0;
    void forwardMessage(const crsf_header_t *) override { ++replies; }
};

static void sendWifiCommand(CRSFRouter &router, CRSFConnector *connector, commandStep_e step)
{
    uint8_t buffer[CRSF_MAX_PACKET_LEN] = {};
    auto *frame = reinterpret_cast<crsf_ext_header_t *>(buffer);
    frame->payload[0] = luaWebUpdate.common.id;
    frame->payload[1] = step;
    router.SetExtendedHeaderAndCrc(frame, CRSF_FRAMETYPE_PARAMETER_WRITE, CRSF_EXT_FRAME_SIZE(2),
                                   CRSF_ADDRESS_CRSF_TRANSMITTER, CRSF_ADDRESS_RADIO_TRANSMITTER);
    router.processMessage(connector, reinterpret_cast<crsf_header_t *>(frame));
}

void wmWifiCommandRequiresTrustedFreshDisarmAndConfirmation()
{
    CRSFRouter router;
    WmWifiFixture endpoint;
    WifiTestConnector serial, unknown;
    endpoint.begin();
    router.addEndpoint(&endpoint);
    crsfRouter.addConnector(&serial);
    serial.addDevice(CRSF_ADDRESS_RADIO_TRANSMITTER);
    testSerialConnector = &serial;
    connectionState = disconnected;
    InBindingMode = true;
    armBeforeTransition = false;
    nativeClockMs() = 100;
    WmAnalogArming::serialState().observe(false, 100);
#if defined(WMESPNOW)
    WmTxEspNow::startup.begin(false, 100);
    testBridgeMode = false;
#endif

    sendWifiCommand(router, &unknown, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);
    TEST_ASSERT_TRUE(InBindingMode);
    TEST_ASSERT_GREATER_THAN_UINT(0, serial.replies);

    sendWifiCommand(router, &serial, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);
    sendWifiCommand(router, &serial, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsAskConfirm, luaWebUpdate.step);
    nativeClockMs() = 200;
    sendWifiCommand(router, &serial, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);

    WmAnalogArming::serialState().observe(false, 201);
    nativeClockMs() = 201;
    sendWifiCommand(router, &serial, lcsClick);
    armBeforeTransition = true;
    sendWifiCommand(router, &serial, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);

    armBeforeTransition = false;
    WmAnalogArming::serialState().observe(false, 202);
    nativeClockMs() = 202;
    sendWifiCommand(router, &serial, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsAskConfirm, luaWebUpdate.step);
    sendWifiCommand(router, &serial, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsExecuting, luaWebUpdate.step);
    TEST_ASSERT_EQUAL_INT(wifiUpdate, connectionState);
    TEST_ASSERT_FALSE(InBindingMode);

    crsfRouter.removeConnector(&serial);
    testSerialConnector = nullptr;
}

#if defined(WMESPNOW)
void wmWifiCommandUsesOnlySelectedWirelessInput()
{
    CRSFRouter router;
    WmWifiFixture endpoint;
    WifiTestConnector serial, wireless;
    endpoint.begin();
    router.addEndpoint(&endpoint);
    crsfRouter.addConnector(&serial);
    serial.addDevice(CRSF_ADDRESS_RADIO_TRANSMITTER);
    testSerialConnector = &serial;
    wirelessConnector = &wireless;
    testBridgeMode = false;
    armBeforeTransition = false;
    connectionState = disconnected;
    nativeClockMs() = 300;
    WmAnalogArming::serialState().observe(false, 300);
    WmTxEspNow::startup.begin(true, 300);

    sendWifiCommand(router, &wireless, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    sendWifiCommand(router, &serial, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsAskConfirm, luaWebUpdate.step);
    sendWifiCommand(router, &serial, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);

    TEST_ASSERT_TRUE(WmTxEspNow::startup.acceptWireless(301));
    nativeClockMs() = 301;
    WmAnalogArming::wirelessState().observe(false, 301);
    sendWifiCommand(router, &wireless, lcsClick);
    TEST_ASSERT_EQUAL_INT(lcsAskConfirm, luaWebUpdate.step);
    sendWifiCommand(router, &wireless, lcsCancel);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    sendWifiCommand(router, &wireless, lcsConfirmed);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);

    sendWifiCommand(router, &wireless, lcsClick);
    armBeforeTransition = true;
    sendWifiCommand(router, &wireless, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(lcsIdle, luaWebUpdate.step);
    TEST_ASSERT_NOT_EQUAL(wifiUpdate, connectionState);
    armBeforeTransition = false;
    WmAnalogArming::wirelessState().observe(false, 302);
    nativeClockMs() = 302;
    sendWifiCommand(router, &wireless, lcsClick);
    sendWifiCommand(router, &wireless, lcsConfirmed);
    TEST_ASSERT_EQUAL_INT(wifiUpdate, connectionState);

    connectionState = disconnected;
    luaWebUpdate.step = lcsIdle;
    testBridgeMode = true;
    sendWifiCommand(router, &wireless, lcsClick);
    TEST_ASSERT_EQUAL_INT(wifiUpdate, connectionState);

    crsfRouter.removeConnector(&serial);
    testSerialConnector = nullptr;
    wirelessConnector = nullptr;
    testBridgeMode = false;
    WmTxEspNow::startup.begin(false, 303);
}
#endif
