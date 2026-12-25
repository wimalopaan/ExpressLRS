// Compile the production hooks with a MultiSwitch transport test double.
#define WMEXTENSION 1
#define TARGET_RX 1
#define WMSUMDV3_SWITCH 1
#define WMRGBLED_SWITCH 1
#define HAS_WM_MULTISWITCH 1

#include "unity.h"
#include "common.h"
#include "../../src/wm_rx_hooks.h"

uint32_t ChannelData[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS]{};

namespace WmMultiSwitch
{
bool acceptsRouterInput(const CRSFConnector *);
void receive(const crsf_header_t *);
}

#include "../../src/rx_wmextension.cpp"
#include "../../src/wm_rx_hooks.cpp"

namespace
{
bool acceptInput;
unsigned received;
const WmRx::Commands *observed;
uint8_t switchAtReceive;
unsigned callbacks;
void onSwitch(const MultiSwitch *) { ++callbacks; }
}

void wmRxHooksObserve(const WmRx::Commands *commands) { observed = commands; }

namespace WmMultiSwitch
{
bool acceptsRouterInput(const CRSFConnector *) { return acceptInput; }
void receive(const crsf_header_t *)
{
    ++received;
    switchAtReceive = observed->multiSwitch().switches()[0];
}
}

void wmRawHookPreservesRoutingAndOrder()
{
    WmRx::Commands commands;
    observed = &commands;
    acceptInput = true;
    received = 0;
    callbacks = 0;
    commands.registerCallback(onSwitch);
    uint8_t bytes[] = {0xee, 8, CRSF_FRAMETYPE_COMMAND, 0xc0, CRSF_ADDRESS_RADIO_TRANSMITTER,
                       CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET, 240, 0x81, 0};
    auto *frame = reinterpret_cast<crsf_header_t *>(bytes);
    TEST_ASSERT_FALSE(commands.handleWmRaw(nullptr, frame));
    TEST_ASSERT_EQUAL_UINT8(0x81, commands.multiSwitch().switches()[0]);
    TEST_ASSERT_EQUAL_UINT8(0x81, switchAtReceive);
    TEST_ASSERT_EQUAL_UINT(1, received);
    TEST_ASSERT_EQUAL_UINT(1, callbacks);

    acceptInput = false;
    bytes[8] = 0;
    TEST_ASSERT_TRUE(commands.handleWmRaw(nullptr, frame));
    TEST_ASSERT_EQUAL_UINT(1, received);
    TEST_ASSERT_EQUAL_UINT(1, callbacks);
    TEST_ASSERT_EQUAL_UINT8(0x81, commands.multiSwitch().switches()[0]);

    acceptInput = true;
    bytes[3] = CRSF_ADDRESS_BROADCAST;
    TEST_ASSERT_FALSE(commands.handleWmRaw(nullptr, frame));
    TEST_ASSERT_EQUAL_UINT(1, received);
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT(2, received);
    TEST_ASSERT_EQUAL_UINT(2, callbacks);
    TEST_ASSERT_EQUAL_UINT8(0, switchAtReceive);
}

void wmMessageHookHandlesSwitchesAndLeavesOtherCommandsAlone()
{
    WmRx::Commands commands;
    observed = &commands;
    received = 0;
    uint8_t mixed[] = {0xee, 13, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_BROADCAST,
                       CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET4M,
                       2, 240, 0, 1, 248, 0, 4, 0};
    auto *frame = reinterpret_cast<crsf_header_t *>(mixed);
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT8(1, commands.multiSwitch().switches()[0]);
    TEST_ASSERT_TRUE(commands.multiSwitch().ledState(1));
    TEST_ASSERT_EQUAL_UINT(1, received);

    mixed[4] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    mixed[10] = 0;
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT8(1, commands.multiSwitch().switches()[0]);
    TEST_ASSERT_EQUAL_UINT(2, received);

    mixed[5] = CRSF_COMMAND_CC;
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT(2, received);
    mixed[5] = 0;
    TEST_ASSERT_FALSE(commands.handleWmMessage(frame));
    mixed[1] = 5;
    TEST_ASSERT_FALSE(commands.handleWmMessage(frame));
}

void wmHookPreservesCommandCrcAndExtraChannels()
{
    WmRx::Commands commands;
    observed = &commands;
    received = 0;
    uint8_t frameBytes[] = {0xee, 10, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_BROADCAST,
                            CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_COMMAND_SWITCH,
                            CRSF_SUBCMD_SWITCH_SET4, 240, 0, 1, 0, 0};
    frameBytes[10] = crsfCommandCrc(frameBytes + 2, frameBytes[1] - 2);
    auto *frame = reinterpret_cast<crsf_header_t *>(frameBytes);
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT8(1, commands.multiSwitch().switches()[0]);
    frameBytes[9] = 0;
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT8(1, commands.multiSwitch().switches()[0]);
    TEST_ASSERT_EQUAL_UINT(2, received);

    uint8_t channels[25] = {0xee, 23, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_BROADCAST,
                            CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_COMMAND_CC,
                            CRSF_SUBCMD_CC_SETCHANNEL_EXT, 2, 127};
    frame = reinterpret_cast<crsf_header_t *>(channels);
    TEST_ASSERT_TRUE(commands.handleWmMessage(frame));
    TEST_ASSERT_EQUAL_UINT8(2, commands.multiSwitch().channelFlags());
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID +
                            (CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_STD_MIN) / 2,
                            ChannelData[CRSF_NUM_CHANNELS]);
    uint32_t separateChannels[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS]{};
    ChannelData[CRSF_NUM_CHANNELS] = 77;
    MultiSwitch bridgeSwitch;
    bridgeSwitch.decode(channels + 5, 19, false, separateChannels);
    TEST_ASSERT_EQUAL_UINT32(77, ChannelData[CRSF_NUM_CHANNELS]);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_MID +
                            (CRSF_CHANNEL_VALUE_STD_MAX - CRSF_CHANNEL_VALUE_STD_MIN) / 2,
                            separateChannels[CRSF_NUM_CHANNELS]);
    TEST_ASSERT_EQUAL_UINT8(2, bridgeSwitch.channelFlags());
    TEST_ASSERT_EQUAL_UINT(2, received);
}
