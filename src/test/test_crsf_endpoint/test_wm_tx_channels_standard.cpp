#define TARGET_TX 1
#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1

#include "unity.h"
#include "../../lib/tx-crsf/TXModuleEndpoint.h"
#include "CRSFHandset.h"
#include "OTA.h"
#include <cstring>

class WmStandardChannelFixture
{
public:
    void RcPacketToChannelsData(const crsf_header_t *message, uint8_t offset);
};

#define TXModuleEndpoint WmStandardChannelFixture
#include "../../lib/tx-crsf/WmTxChannels.cpp"
#undef TXModuleEndpoint

namespace
{
class MockStandardHandset : public Handset
{
public:
    void Begin() override {}
    void End() override {}
    void handleInput() override {}
};
unsigned overrides, received;
void applyOverrides(uint32_t *channels, size_t, uint8_t) { ++overrides; channels[0] = 1234; }
void receiveChannels() { ++received; }
}

void wmTxChannelsWithoutAnalogKeepAllChannels()
{
    MockStandardHandset mock;
    handset = &mock;
    mock.setRcChannelsOverrideCallback(applyOverrides);
    mock.setRCDataCallback(receiveChannels);
    overrides = received = 0;
    for (auto &ch : ChannelData) ch = 55;
    uint8_t frame[27] = {};
    frame[1] = CRSF_FRAME_SIZE(sizeof(crsf_channels_t)) + 1;
    frame[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    frame[25] = CRSF_CHANNELS_STATUS_ARMED;
    WmStandardChannelFixture fixture;
    isArmed = false;
    fixture.RcPacketToChannelsData((const crsf_header_t *)frame, 0);
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT32(1234, ChannelData[0]);
    TEST_ASSERT_EQUAL_UINT32(0, ChannelData[1]);
    fixture.RcPacketToChannelsData((const crsf_header_t *)frame, 16);
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT32(0, ChannelData[16]);
    TEST_ASSERT_EQUAL_UINT(1, overrides);
    TEST_ASSERT_EQUAL_UINT(2, received);
    handset = nullptr;
}
