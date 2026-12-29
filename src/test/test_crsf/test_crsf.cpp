#include <cassert>
#include <cstdint>
#include <iostream>
#include <unity.h>
#include "../test_msp/mock_serial.h"

#include "CRSFRouter.h"
#include "CRSFParser.h"
#include "common.h"
#include "options.h"

#if defined(WMEXTENSION) && defined(WMESPNOW)
#include "WmTxBridgeEndpoint.h"

static std::function<void()> pendingBridgeAction;
static unsigned bridgeWifiStarts;
static uint8_t bridgeSavedPower;
static unsigned bridgePowerWrites;
static bool bridgePowerSaveSucceeds;
void deferExecutionMicros(unsigned long, std::function<void()> action) { pendingBridgeAction = action; }
static void startBridgeWifi() { ++bridgeWifiStarts; }
static bool saveBridgePower(uint8_t power)
{
    ++bridgePowerWrites;
    if (!bridgePowerSaveSucceeds)
        return false;
    bridgeSavedPower = power;
    return true;
}
void test_bridge_power_persists_in_eeprom();
void test_bridge_power_persists_in_nvs();
#endif

using namespace std;

#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
uint32_t ChannelData[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS];
#else
uint32_t ChannelData[CRSF_NUM_CHANNELS];
#endif

GENERIC_CRC8 test_crc(CRSF_CRC_POLY);

class MockEndpoint : public CRSFEndpoint
{
public:
    MockEndpoint() : CRSFEndpoint(CRSF_ADDRESS_CRSF_RECEIVER) {}
    void handleMessage(const crsf_header_t *message) override {}

    // mock class helper methods
    void fireDevicePacket() { sendDeviceInformationPacket(); }
    void sendParamUpdateReq(crsf_addr_e destAddr, uint8_t paramId, uint8_t paramIndex, uint32_t value, uint8_t valueSize)
    {
        assert(valueSize > 0 && valueSize <= 4);
        uint8_t payload[4] = {0};
        for (size_t i = 0; i < valueSize; ++i)
            payload[i] = static_cast<uint8_t>((value >> ((valueSize - 1 - i) * 8)) & 0xFF);
        parameterUpdateReq(destAddr, paramId, paramIndex, payload, valueSize);
    }
} crsfEndpoint;

class MockConnector : public CRSFConnector {
public:
    void forwardMessage(const crsf_header_t *message) override {
        for (int i=0 ; i<message->frame_size + CRSF_FRAME_NOT_COUNTED_BYTES ; i++)
        {
            data.push_back(((uint8_t*)message)[i]);
        }
    }
    std::vector<uint8_t> data;
} connector;

CRSFRouter crsfRouter;

void test_frame_fits_buffer(void)
{
    uint8_t buf[CRSF_MAX_PACKET_LEN + 1] = {CRSF_ADDRESS_CRSF_RECEIVER};
    // [sync][len][len bytes...] must fit, len counts type ... crc
    buf[1] = sizeof(buf) - CRSF_FRAME_NOT_COUNTED_BYTES;
    TEST_ASSERT_TRUE(crsfFrameFitsBuffer(buf, sizeof(buf)));
    buf[1] = 0;
    TEST_ASSERT_TRUE(crsfFrameFitsBuffer(buf, sizeof(buf)));

    for (unsigned len = sizeof(buf) - CRSF_FRAME_NOT_COUNTED_BYTES + 1; len <= 255; len++)
    {
        buf[1] = len;
        TEST_ASSERT_FALSE(crsfFrameFitsBuffer(buf, sizeof(buf)));
    }
    // a buffer too short for the length byte
    TEST_ASSERT_FALSE(crsfFrameFitsBuffer(buf, 1));
}

void test_ver_to_u32(void)
{
    constexpr struct tagVerItem {
        const char verStr[128];
        const uint32_t verU32;
    } VERSION_STRINGS[] = {
        {{108,117,97,45,102,111,108,100,101,114,45,117,112,100,97,116,101,32,73,83,77,50,71,52,0}, (OTA_VERSION_ID << 16)}, // lua-folder-update ISM2G4
        {{0x32, 0x2e, 0x32, 0x2e, 0x31, 0x35, 32,73,83,77,50,71,52,0}, 0x0002020f}, // 2.2.15 ISM2G4
        {{0x31, 0x2e, 0x32, 0x2e, 0x33, 0x2e, 0x34, 32,73,83,77,50,71,52,0}, 0x01020304}, // 1.2.3.4 ISM2G4
        {{0x31, 0x30, 0x30, 0x2e, 0x32, 0x35, 0x35, 32,0}, (OTA_VERSION_ID << 16)}, // 100.255(space)
        {"3.1.2",0x00030102},
        {"4.x.x-maint",0x00040000},
        {{0}, 0},
    };

    const struct tagVerItem *ver = VERSION_STRINGS;
    while (ver->verStr[0])
    {
        extern uint32_t VersionStrToU32(const char *verStr);

        TEST_ASSERT_EQUAL_HEX32(ver->verU32, VersionStrToU32(ver->verStr));
        ++ver;
    }
}

void test_device_info(void)
{
    TEST_ASSERT_EQUAL(22, DEVICE_INFORMATION_PAYLOAD_LENGTH);
    TEST_ASSERT_EQUAL(28, DEVICE_INFORMATION_LENGTH);

    crsfEndpoint.sendParamUpdateReq(CRSF_ADDRESS_FLIGHT_CONTROLLER, CRSF_FRAMETYPE_DEVICE_PING, 0, 0, 1);
    crsfEndpoint.fireDevicePacket();

    crsf_ext_header_t *header = (crsf_ext_header_t *) connector.data.data();

    TEST_ASSERT_EQUAL(26, header->frame_size);
    TEST_ASSERT_EQUAL(CRSF_FRAMETYPE_DEVICE_INFO, header->type);
    TEST_ASSERT_EQUAL(CRSF_ADDRESS_FLIGHT_CONTROLLER, header->dest_addr);
    TEST_ASSERT_EQUAL(CRSF_ADDRESS_FLIGHT_CONTROLLER, header->device_addr);
    TEST_ASSERT_EQUAL(CRSF_ADDRESS_CRSF_RECEIVER, header->orig_addr);
    TEST_ASSERT_EQUAL(DEVICE_INFORMATION_FRAME_SIZE, header->frame_size);

    uint8_t *data = connector.data.data() + sizeof(crsf_ext_header_t);
    uint8_t compare [] = {'t', 'e', 's', 't', 'i', 'n', 'g', 0x0, 0x45, 0x4c, 0x52, 0x53, 0x0, 0x0, 0x0, 0x0, 0x0, 1, 2, 3, 0x0, 0x0};
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    compare[19] |= 0x80;
#endif

    TEST_ASSERT_EQUAL_INT8_ARRAY(compare, data, sizeof(compare));

    TEST_ASSERT_EQUAL(test_crc.calc(connector.data.data() + 2, DEVICE_INFORMATION_LENGTH-3), connector.data.data()[DEVICE_INFORMATION_LENGTH - 1]);
}

void test_bridge_parser_accepts_transmitter_address_without_routing(void)
{
    uint8_t frame[] = {CRSF_ADDRESS_CRSF_TRANSMITTER, 4, CRSF_FRAMETYPE_HEARTBEAT, 0,
                       CRSF_ADDRESS_RADIO_TRANSMITTER, 0};
    frame[5] = test_crc.calc(frame + 2, 3);
    connector.data.clear();
    unsigned found = 0;
    CRSFParser parser(false, true);
    parser.processBytes(nullptr, frame, sizeof(frame), [&](const crsf_header_t *message) {
        ++found;
        TEST_ASSERT_EQUAL_UINT8_ARRAY(frame, reinterpret_cast<const uint8_t *>(message), sizeof(frame));
    });
    TEST_ASSERT_EQUAL_UINT(1, found);
    TEST_ASSERT_TRUE(connector.data.empty());

    frame[5] ^= 1;
    parser.processBytes(nullptr, frame, sizeof(frame), [&](const crsf_header_t *) { ++found; });
    TEST_ASSERT_EQUAL_UINT(1, found);
}

void test_default_parser_still_routes_frames(void)
{
    uint8_t frame[] = {CRSF_SYNC_BYTE, 2, CRSF_FRAMETYPE_LINK_STATISTICS, 0};
    frame[3] = test_crc.calc(frame + 2, 1);
    connector.data.clear();
    CRSFParser parser;
    parser.processBytes(nullptr, frame, sizeof(frame));
    TEST_ASSERT_EQUAL_UINT(sizeof(frame), connector.data.size());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(frame, connector.data.data(), sizeof(frame));
}

#if defined(WMEXTENSION) && defined(WMESPNOW)
void test_bridge_device_discovery_and_parameters(void)
{
    WmTxBridgeEndpoint bridge;
    bridgeSavedPower = 12;
    bridgePowerWrites = 0;
    bridgePowerSaveSucceeds = true;
    bridge.begin(startBridgeWifi, bridgeSavedPower, saveBridgePower);
    uint8_t ping[sizeof(crsf_ext_header_t) + CRSF_FRAME_CRC_SIZE]{};
    crsfRouter.SetExtendedHeaderAndCrc(reinterpret_cast<crsf_ext_header_t *>(ping),
        CRSF_FRAMETYPE_DEVICE_PING, CRSF_EXT_FRAME_SIZE(0), CRSF_ADDRESS_BROADCAST,
        CRSF_ADDRESS_FLIGHT_CONTROLLER);
    connector.data.clear();
    TEST_ASSERT_FALSE(bridge.process(reinterpret_cast<const crsf_header_t *>(ping), false));
    TEST_ASSERT_FALSE(connector.data.empty());
    const auto *info = reinterpret_cast<const crsf_ext_header_t *>(connector.data.data());
    TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_DEVICE_INFO, info->type);
    TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_ESPNOW_BRIDGE, info->orig_addr);
    TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_FLIGHT_CONTROLLER, info->dest_addr);
    TEST_ASSERT_EQUAL_STRING(device_name, reinterpret_cast<const char *>(info->payload));
    const auto *details = reinterpret_cast<const deviceInformationPacket_t *>(
        info->payload + strlen(device_name) + 1);
    TEST_ASSERT_EQUAL_UINT8(7, details->fieldCnt);
    TEST_ASSERT_EQUAL_UINT8(test_crc.calc(connector.data.data() + 2, connector.data.size() - 3),
                            connector.data.back());

    reinterpret_cast<crsf_ext_header_t *>(ping)->dest_addr = CRSF_ADDRESS_ESPNOW_BRIDGE;
    connector.data.clear();
    TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(ping), true));
    TEST_ASSERT_EQUAL_UINT8(CRSF_FRAMETYPE_DEVICE_INFO, connector.data[2]);

    uint8_t read[sizeof(crsf_ext_header_t) + 2 + CRSF_FRAME_CRC_SIZE]{};
    auto *request = reinterpret_cast<crsf_ext_header_t *>(read);
    request->payload[0] = 1;
    request->payload[1] = 0;
    crsfRouter.SetExtendedHeaderAndCrc(request, CRSF_FRAMETYPE_PARAMETER_READ, CRSF_EXT_FRAME_SIZE(2),
        CRSF_ADDRESS_ESPNOW_BRIDGE, CRSF_ADDRESS_FLIGHT_CONTROLLER);
    connector.data.clear();
    TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), false));
    TEST_ASSERT_EQUAL_STRING("Searching", reinterpret_cast<const char *>(connector.data.data() + 14));
    connector.data.clear();
    TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
    TEST_ASSERT_EQUAL_STRING("Connected", reinterpret_cast<const char *>(connector.data.data() + 14));

    uint8_t write[sizeof(crsf_ext_header_t) + 2 + CRSF_FRAME_CRC_SIZE]{};
    auto *command = reinterpret_cast<crsf_ext_header_t *>(write);
    command->payload[0] = 2;
    crsfRouter.SetExtendedHeaderAndCrc(command, CRSF_FRAMETYPE_PARAMETER_WRITE, CRSF_EXT_FRAME_SIZE(2),
        CRSF_ADDRESS_ESPNOW_BRIDGE, CRSF_ADDRESS_FLIGHT_CONTROLLER);
    auto commandStep = [&](uint8_t step) {
        command->payload[1] = step;
        connector.data.clear();
        TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(write), false));
    };
    pendingBridgeAction = nullptr;
    bridgeWifiStarts = 0;
    commandStep(lcsConfirmed);
    TEST_ASSERT_FALSE(bool(pendingBridgeAction));
    commandStep(lcsClick);
    TEST_ASSERT_FALSE(connector.data.empty());
    commandStep(lcsConfirmed);
    TEST_ASSERT_TRUE(bool(pendingBridgeAction));
    TEST_ASSERT_EQUAL_UINT(0, bridgeWifiStarts);
    commandStep(lcsCancel);
    pendingBridgeAction();
    TEST_ASSERT_EQUAL_UINT(0, bridgeWifiStarts);
    commandStep(lcsClick);
    commandStep(lcsConfirmed);
    pendingBridgeAction();
    TEST_ASSERT_EQUAL_UINT(1, bridgeWifiStarts);

    request->payload[0] = 3;
    auto readPower = [&]() {
        connector.data.clear();
        TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
        TEST_ASSERT_EQUAL_STRING("TX Power Limit", reinterpret_cast<const char *>(connector.data.data() + 9));
    };
    readPower();
    TEST_ASSERT_EQUAL_UINT8(12, connector.data[24]);
    TEST_ASSERT_EQUAL_UINT8(2, connector.data[25]);
    TEST_ASSERT_EQUAL_UINT8(20, connector.data[26]);
    command->payload[0] = 3;
    command->payload[1] = 1;
    bridge.process(reinterpret_cast<const crsf_header_t *>(write), true);
    command->payload[1] = 21;
    bridge.process(reinterpret_cast<const crsf_header_t *>(write), true);
    TEST_ASSERT_EQUAL_UINT(0, bridgePowerWrites);
    command->payload[1] = 15;
    bridge.process(reinterpret_cast<const crsf_header_t *>(write), true);
    TEST_ASSERT_EQUAL_UINT(1, bridgePowerWrites);
    TEST_ASSERT_EQUAL_UINT8(15, bridgeSavedPower);
    readPower();
    TEST_ASSERT_EQUAL_UINT8(15, connector.data[24]);
    bridgePowerSaveSucceeds = false;
    command->payload[1] = 20;
    bridge.process(reinterpret_cast<const crsf_header_t *>(write), true);
    readPower();
    TEST_ASSERT_EQUAL_UINT8(15, connector.data[24]);
    request->payload[0] = 4;
    connector.data.clear();
    TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
    TEST_ASSERT_EQUAL_STRING("Save failed", reinterpret_cast<const char *>(connector.data.data() + 17));

    auto readInfo = [&](uint8_t index, const char *name, const char *value) {
        request->payload[0] = index;
        connector.data.clear();
        TEST_ASSERT_TRUE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
        TEST_ASSERT_EQUAL_STRING(name, reinterpret_cast<const char *>(connector.data.data() + 9));
        TEST_ASSERT_EQUAL_STRING(value, reinterpret_cast<const char *>(connector.data.data() + 10 + strlen(name)));
    };
    char wmVersion[11];
    char wmFeatures[11];
    snprintf(wmVersion, sizeof(wmVersion), "%lu", static_cast<unsigned long>(WmFeatures::Version));
    snprintf(wmFeatures, sizeof(wmFeatures), "0x%08lX", static_cast<unsigned long>(WmFeatures::Mask));
    readInfo(5, version, commit);
    readInfo(6, "WM Version", wmVersion);
    readInfo(7, "WM Features", wmFeatures);

    request->dest_addr = CRSF_ADDRESS_CRSF_TRANSMITTER;
    connector.data.clear();
    TEST_ASSERT_FALSE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
    TEST_ASSERT_TRUE(connector.data.empty());
    request->dest_addr = CRSF_ADDRESS_BROADCAST;
    TEST_ASSERT_FALSE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
    TEST_ASSERT_TRUE(connector.data.empty());
    request->dest_addr = CRSF_ADDRESS_ESPNOW_BRIDGE;
    request->frame_size = CRSF_EXT_FRAME_SIZE(0) - 1;
    TEST_ASSERT_FALSE(bridge.process(reinterpret_cast<const crsf_header_t *>(read), true));
    TEST_ASSERT_TRUE(connector.data.empty());
}
#endif

// Unity setup/teardown
void setUp() {}
void tearDown() {}

int main(int argc, char **argv)
{
    connector.addDevice(CRSF_ADDRESS_FLIGHT_CONTROLLER); // our connector sends to the FC
    crsfRouter.addConnector(&connector);
    crsfRouter.addEndpoint(&crsfEndpoint);

    UNITY_BEGIN();
    RUN_TEST(test_frame_fits_buffer);
    RUN_TEST(test_ver_to_u32);
    RUN_TEST(test_device_info);
    RUN_TEST(test_bridge_parser_accepts_transmitter_address_without_routing);
    RUN_TEST(test_default_parser_still_routes_frames);
#if defined(WMEXTENSION) && defined(WMESPNOW)
    RUN_TEST(test_bridge_device_discovery_and_parameters);
    RUN_TEST(test_bridge_power_persists_in_eeprom);
    RUN_TEST(test_bridge_power_persists_in_nvs);
#endif
    UNITY_END();

    return 0;
}
