#define TARGET_TX 1
#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1
#define WMRXTX_ANALOG 1
#define GPIO_PIN_ADC_INPUTS_COUNT 3

#include "unity.h"
#include "../../lib/tx-crsf/TXModuleEndpoint.h"
#include "CRSFHandset.h"
#include "OTA.h"
#include <cstring>

class WmChannelFixture
{
public:
    void RcPacketToChannelsData(const crsf_header_t *message, uint8_t offset);
};

#define TXModuleEndpoint WmChannelFixture
#include "../../lib/tx-crsf/WmTxChannels.cpp"
#undef TXModuleEndpoint

uint32_t ChannelData[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS];
Handset *handset;

namespace
{
class MockHandset : public Handset
{
public:
    void Begin() override {}
    void End() override {}
    void handleInput() override {}
};

unsigned overrideCalls;
unsigned receivedCalls;
void overrideChannels(uint32_t *channels, size_t count, uint8_t offset)
{
    ++overrideCalls;
    TEST_ASSERT_EQUAL_UINT(CRSF_NUM_CHANNELS, count);
    TEST_ASSERT_EQUAL_UINT8(0, offset);
    channels[4] = CRSF_CHANNEL_VALUE_STD_MAX;
}
void dataReceived() { ++receivedCalls; }

void makeFrame(uint8_t *frame, const uint16_t *values, bool status)
{
    memset(frame, 0, 27);
    frame[1] = CRSF_FRAME_SIZE(sizeof(crsf_channels_t)) + (status ? 1 : 0);
    frame[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    for (unsigned ch = 0; ch < CRSF_NUM_CHANNELS; ++ch)
        for (unsigned bit = 0; bit < 11; ++bit)
            if (values[ch] & (1U << bit))
                frame[3 + (ch * 11 + bit) / 8] |= 1U << ((ch * 11 + bit) % 8);
}
}

void wmTxChannelsPreserveArmingOverridesAndAnalogOwnership()
{
    MockHandset mock;
    handset = &mock;
    mock.setRcChannelsOverrideCallback(overrideChannels);
    mock.setRCDataCallback(dataReceived);
    overrideCalls = receivedCalls = 0;
    for (auto &ch : ChannelData) ch = 77;

    uint16_t values[CRSF_NUM_CHANNELS];
    for (unsigned i = 0; i < CRSF_NUM_CHANNELS; ++i) values[i] = 100 + i;
    uint8_t frame[27];
    makeFrame(frame, values, false);
    WmChannelFixture fixture;
    isArmed = false;
    fixture.RcPacketToChannelsData((const crsf_header_t *)frame, 0);
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT(1, overrideCalls);
    TEST_ASSERT_EQUAL_UINT(1, receivedCalls);
    for (unsigned i = 0; i < 3; ++i) TEST_ASSERT_EQUAL_UINT32(77, ChannelData[i]);
    TEST_ASSERT_EQUAL_UINT32(103, ChannelData[3]);
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_STD_MAX, ChannelData[4]);

    makeFrame(frame, values, true);
    frame[25] = 0;
    fixture.RcPacketToChannelsData((const crsf_header_t *)frame, 16);
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT(1, overrideCalls);
    TEST_ASSERT_EQUAL_UINT(2, receivedCalls);
    for (unsigned i = 0; i < CRSF_NUM_CHANNELS; ++i)
        TEST_ASSERT_EQUAL_UINT32(values[i], ChannelData[16 + i]);

    fixture.RcPacketToChannelsData((const crsf_header_t *)frame, 0);
    TEST_ASSERT_FALSE(isArmed);
    TEST_ASSERT_EQUAL_UINT(2, overrideCalls);
    TEST_ASSERT_EQUAL_UINT(3, receivedCalls);
    frame[25] = CRSF_CHANNELS_STATUS_ARMING_MODE_CH5;
    fixture.RcPacketToChannelsData((const crsf_header_t *)frame, 0);
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT(3, overrideCalls);
    TEST_ASSERT_EQUAL_UINT(4, receivedCalls);
    handset = nullptr;
}
