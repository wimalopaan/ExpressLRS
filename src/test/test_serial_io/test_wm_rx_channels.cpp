#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1
#define WMESPNOW 1
#define WMESPNOW_SLAVE 1
#define TARGET_RX 1

#include "unity.h"
#include "../../src/wm_rx_channels.h"

void test_wm_rx_channel_availability()
{
    uint32_t channels[32];
    for (auto &channel : channels)
        channel = CRSF_CHANNEL_VALUE_UNSET;

    rxRadioMode = RxRadioMode::Ota;
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    TEST_ASSERT_TRUE(WmRxChannels::channelInCurrentMode(0, channels));
    TEST_ASSERT_FALSE(WmRxChannels::channelInCurrentMode(8, channels));
    TEST_ASSERT_TRUE(WmRxChannels::channelInCurrentMode(13, channels));
    channels[16] = 100;
    channels[31] = 200;
    TEST_ASSERT_EQUAL_HEX32(0, WmRxChannels::appendExtendedChannels(0, channels));

    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    TEST_ASSERT_EQUAL_HEX32(4, WmRxChannels::appendExtendedChannels(4, channels));
    OtaNumChannels = 32; // The OTA library in this suite is built without WM extensions.
    TEST_ASSERT_EQUAL_HEX32(0x80010004, WmRxChannels::appendExtendedChannels(4, channels));
    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    rxRadioMode = RxRadioMode::EspNowSlave;
    TEST_ASSERT_FALSE(WmRxChannels::channelInCurrentMode(0, channels));
    channels[0] = 500;
    TEST_ASSERT_TRUE(WmRxChannels::channelInCurrentMode(0, channels));
    TEST_ASSERT_EQUAL_HEX32(0x80010000, WmRxChannels::appendExtendedChannels(0, channels));
    TEST_ASSERT_EQUAL_HEX32(0x80010000, WmRxChannels::appendExtendedChannels(0, channels));
    rxRadioMode = RxRadioMode::Ota;
}

void test_wm_rx_serial_frame_freshness()
{
    uint32_t channels[32];
    for (auto &channel : channels)
        channel = CRSF_CHANNEL_VALUE_UNSET;

    rxRadioMode = RxRadioMode::Ota;
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    OtaResetChannelDataComplete();
    connectionHasModelMatch = false;
    TEST_ASSERT_TRUE(WmRxChannels::serialFrameStale(channels));
    for (unsigned ch = 0; ch < 8; ++ch)
        channels[ch] = CRSF_CHANNEL_VALUE_MID;
    TEST_ASSERT_FALSE(WmRxChannels::serialFrameStale(channels));

    rxRadioMode = RxRadioMode::EspNowSlave;
    TEST_ASSERT_TRUE(WmRxChannels::serialFrameStale(channels));
    connectionHasModelMatch = true;
    OtaResetChannelDataComplete();
    channels[0] = CRSF_CHANNEL_VALUE_UNSET;
    TEST_ASSERT_FALSE(WmRxChannels::serialFrameStale(channels));
    rxRadioMode = RxRadioMode::Ota;
}
