#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)

#include "OTA.h"
#include "WmOta.h"
#include "common.h"
#include "unity.h"

uint32_t ChannelData[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS];

namespace
{
void fillChannels(uint32_t *channels)
{
    for (unsigned i = 0; i < 32; ++i)
        channels[i] = 2 * (20 + 17 * i);
    channels[4] = CRSF_CHANNEL_VALUE_STD_MAX;
}

void checkChannels(const uint32_t *actual, const uint32_t *input, unsigned first, unsigned count)
{
    for (unsigned i = first; i < first + count; ++i)
        TEST_ASSERT_EQUAL_UINT32(input[i] & ~1U, actual[i]);
}
}

void test_wm_fullres_8ch()
{
    uint32_t input[32];
    uint32_t output[32];
    fillChannels(input);
    for (auto &ch : output)
        ch = 0xcccc;
    linkStats.uplink_TX_Power = 6;
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    OTA_Packet_s packet{};
    OtaPackChannelData(&packet, input, true);
    TEST_ASSERT_EQUAL_HEX8(0x94, reinterpret_cast<uint8_t *>(&packet)[0]);
    TEST_ASSERT_TRUE(OtaUnpackChannelData(&packet, output));
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT8(6, linkStats.uplink_TX_Power);
    checkChannels(output, input, 0, 8);
    TEST_ASSERT_EQUAL_UINT32(BIT_to_CRSF(true), output[13]);
    TEST_ASSERT_EQUAL_UINT32(0xcccc, output[8]);
    TEST_ASSERT_EQUAL_UINT32(0xcccc, output[31]);
}

void test_wm_fullres_12ch()
{
    uint32_t input[32];
    uint32_t output[32]{};
    fillChannels(input);
    linkStats.uplink_TX_Power = 6;
    OtaUpdateSerializers(sm12ch, OTA8_PACKET_SIZE);
    for (unsigned group = 0; group < 4; ++group)
    {
        OTA_Packet_s packet{};
        OtaPackChannelData(&packet, input, true);
        TEST_ASSERT_EQUAL_HEX8(0x94 + 0x20 * group, reinterpret_cast<uint8_t *>(&packet)[0]);
        TEST_ASSERT_TRUE(OtaUnpackChannelData(&packet, output));
        checkChannels(output, input, 0, 4);
        checkChannels(output, input, group ? 8 : 4, 4);
        TEST_ASSERT_EQUAL_UINT32(BIT_to_CRSF(true), output[13]);
    }
}

void test_wm_fullres_32ch_packets()
{
    static const uint8_t expected[4][11] = {
        {0x94, 0x14, 0x94, 0x60, 0xc3, 0x11, 0x24, 0xd5, 0x64, 0xd4, 0x55},
        {0xb4, 0x89, 0xa7, 0xa1, 0xc7, 0x22, 0x68, 0xe5, 0xa5, 0xd8, 0x66},
        {0xd4, 0x9c, 0xb4, 0xe2, 0xcb, 0x33, 0xac, 0xf5, 0xe6, 0xdc, 0x77},
        {0xf4, 0xe0, 0xc4, 0x23, 0xd0, 0x44, 0xf0, 0x05, 0x28, 0xe1, 0x88},
    };
    uint32_t input[32];
    uint32_t output[32];
    for (auto &ch : output)
        ch = CRSF_CHANNEL_VALUE_UNSET;
    fillChannels(input);
    linkStats.uplink_TX_Power = 6;
    OtaUpdateSerializers(sm32chRate4, OTA8_PACKET_SIZE);
    OtaResetChannelDataComplete();
    TEST_ASSERT_TRUE(OtaIsChannelInCurrentMode(31));
    for (unsigned group = 0; group < 4; ++group)
    {
        OTA_Packet_s packet{};
        OtaPackChannelData(&packet, input, true);
        TEST_ASSERT_EQUAL_HEX8_ARRAY(expected[group], &packet, sizeof(expected[group]));
        TEST_ASSERT_TRUE(OtaUnpackChannelData(&packet, output));
        checkChannels(output, input, 4 * group, 4);
        checkChannels(output, input, 16 + 4 * group, 4);
        TEST_ASSERT_EQUAL(group == 3, OtaIsChannelDataComplete(output));
    }
    checkChannels(output, input, 0, 32);

    for (auto &ch : output)
        ch = CRSF_CHANNEL_VALUE_UNSET;
    OtaResetChannelDataComplete();
    OTA_Packet_s packet{};
    OtaPackChannelData(&packet, input, true);
    OtaUnpackChannelData(&packet, output);
    TEST_ASSERT_FALSE(OtaIsChannelDataComplete(output));
}

void test_wm_fullres_16ch_packets()
{
    uint32_t input[32];
    uint32_t output[32];
    fillChannels(input);
    for (auto &ch : output)
        ch = CRSF_CHANNEL_VALUE_UNSET;
    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    OtaSetFullResNextChannelSet(false);
    OtaResetChannelDataComplete();
    TEST_ASSERT_FALSE(OtaIsChannelInCurrentMode(16));
    linkStats.uplink_TX_Power = 5;
    for (unsigned group = 0; group < 2; ++group)
    {
        OTA_Packet_s packet{};
        OtaPackChannelData(&packet, input, true);
        TEST_ASSERT_EQUAL_HEX8(0xa4 + 0x40 * group, reinterpret_cast<uint8_t *>(&packet)[0]);
        TEST_ASSERT_TRUE(OtaUnpackChannelData(&packet, output));
        checkChannels(output, input, 8 * group, 8);
        TEST_ASSERT_EQUAL(group == 1, OtaIsChannelDataComplete(output));
    }
    TEST_ASSERT_EQUAL_UINT32(CRSF_CHANNEL_VALUE_UNSET, output[16]);
}

void test_wm_fullres_32ch_crc()
{
    Crc2Byte standard;
    standard.init(16, ELRS_CRC16_POLY);
    OtaCrcInitializer = 0x1234;
    OtaNonce = 0x56;
    const uint16_t seed = OtaCrcInitializer ^ OtaNonce;
    OTA_Packet_s packet{};
    packet.std.type = PACKET_TYPE_RCDATA;
    const auto bytes = reinterpret_cast<uint8_t *>(&packet);

    OtaUpdateSerializers(sm32chRate4, OTA8_PACKET_SIZE);
    TEST_ASSERT_EQUAL_HEX16(seed, WmOta::fullResCrcSeed(packet, seed, false)); // Downlink link stats share type 0.
    OtaGeneratePacketCrc(&packet);
    TEST_ASSERT_EQUAL_HEX16(standard.calc(bytes, OTA8_CRC_CALC_LEN, seed ^ 0x8000), packet.full.crc);
    TEST_ASSERT_TRUE(OtaValidatePacketCrc(&packet));

    OtaUpdateSerializers(smHybridOr16ch, OTA8_PACKET_SIZE);
    TEST_ASSERT_FALSE(OtaValidatePacketCrc(&packet));
    OtaGeneratePacketCrc(&packet);
    TEST_ASSERT_EQUAL_HEX16(standard.calc(bytes, OTA8_CRC_CALC_LEN, seed), packet.full.crc);
    OtaUpdateSerializers(sm32chRate4, OTA8_PACKET_SIZE);
    TEST_ASSERT_FALSE(OtaValidatePacketCrc(&packet));

    packet.std.type = PACKET_TYPE_DATA;
    OtaGeneratePacketCrc(&packet);
    TEST_ASSERT_EQUAL_HEX16(standard.calc(bytes, OTA8_CRC_CALC_LEN, seed), packet.full.crc);

    packet = {};
    packet.std.type = PACKET_TYPE_SYNC;
    packet.full.sync.sync.switchEncMode = 1;
    packet.full.sync.sync.switchEncMode12 = 1;
    OtaGeneratePacketCrc(&packet);
    TEST_ASSERT_EQUAL_HEX16(standard.calc(bytes, OTA8_CRC_CALC_LEN, OtaCrcInitializer ^ 0x8000), packet.full.crc);
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    TEST_ASSERT_TRUE(OtaValidatePacketCrc(&packet));
    packet.full.crc = standard.calc(bytes, OTA8_CRC_CALC_LEN, OtaCrcInitializer);
    TEST_ASSERT_FALSE(OtaValidatePacketCrc(&packet));
    packet.full.sync.sync.switchEncMode12 = 0;
    OtaGeneratePacketCrc(&packet);
    TEST_ASSERT_EQUAL_HEX16(standard.calc(bytes, OTA8_CRC_CALC_LEN, OtaCrcInitializer), packet.full.crc);
}

void test_wm_switch_mode_migration()
{
    TEST_ASSERT_TRUE(OtaSwitchModeSupported(sm32chRate4, OTA8_PACKET_SIZE));
    TEST_ASSERT_FALSE(OtaSwitchModeSupported(sm32chRate4, OTA4_PACKET_SIZE));
    TEST_ASSERT_EQUAL(sm32chRate4, WmOta::migrateLegacySwitchMode(smHybridOr16ch, OTA8_PACKET_SIZE, false));
    TEST_ASSERT_EQUAL(smHybridOr16ch, WmOta::migrateLegacySwitchMode(smHybridOr16ch, OTA8_PACKET_SIZE, true));
    TEST_ASSERT_EQUAL(smHybridOr16ch, WmOta::migrateLegacySwitchMode(smHybridOr16ch, OTA4_PACKET_SIZE, false));
    TEST_ASSERT_EQUAL(sm12ch, WmOta::migrateLegacySwitchMode(sm12ch, OTA8_PACKET_SIZE, false));
}

void test_wm_fullres_filter()
{
    uint32_t input[32];
    uint32_t output[32]{};
    fillChannels(input);
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    OtaResetChannelDataComplete();
    OTA_Packet_s packet{};
    OtaPackChannelData(&packet, input, false);
    TEST_ASSERT_FALSE(OtaUnpackChannelData(&packet, output));
    input[0] += 200;
    OtaPackChannelData(&packet, input, false);
    TEST_ASSERT_FALSE(OtaUnpackChannelData(&packet, output));
#if defined(WMFILTER32)
#if defined(WMFILTER32W)
    constexpr uint32_t weight = WMFILTER32W;
#else
    constexpr uint32_t weight = 500;
#endif
    TEST_ASSERT_EQUAL_UINT32(((1000 - weight) * (input[0] - 200) + weight * input[0]) / 1000, output[0]);
#else
    TEST_ASSERT_EQUAL_UINT32(input[0], output[0]);
#endif
}

void test_wm_fullres_power_and_arm()
{
    uint32_t input[32];
    uint32_t output[32]{};
    fillChannels(input);
    input[4] = CRSF_CHANNEL_VALUE_1000;
    OtaUpdateSerializers(smWideOr8ch, OTA8_PACKET_SIZE);
    for (uint8_t power = 0; power <= 8; ++power)
    {
        linkStats.uplink_TX_Power = power;
        OTA_Packet_s packet{};
        OtaPackChannelData(&packet, input, false);
        const uint8_t reduced = constrain(power / 2, 1, 4) - 1;
        TEST_ASSERT_EQUAL_HEX8(reduced << 3, reinterpret_cast<uint8_t *>(&packet)[0]);
        TEST_ASSERT_FALSE(OtaUnpackChannelData(&packet, output));
        TEST_ASSERT_FALSE(isArmed);
        TEST_ASSERT_EQUAL_UINT8(2 * (reduced + 1), linkStats.uplink_TX_Power);
        TEST_ASSERT_EQUAL_UINT32(BIT_to_CRSF(false), output[13]);
    }
}

void test_wm_hybrid_packets()
{
    uint32_t input[32]{};
    uint32_t output[32]{};
    input[0] = 0x0123;
    input[1] = 0x4567 & 0x7ff;
    input[2] = 0x89ab & 0x7ff;
    input[3] = 0xcdef & 0x7ff;
    input[4] = CRSF_CHANNEL_VALUE_2000;
    input[5] = CRSF_CHANNEL_VALUE_1000;
    const uint8_t expected[] = {0x4a, 0xd0, 0xfb, 0x49, 0xd2};

    OtaUpdateSerializers(smHybridOr16ch, OTA4_PACKET_SIZE);
    OtaSetHybrid8NextSwitchIndex(0);
    OTA_Packet_s packet{};
    OtaPackChannelData(&packet, input, true);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, &packet.std.rc.ch, sizeof(expected));
    TEST_ASSERT_TRUE(OtaUnpackChannelData(&packet, output));
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT32(SWITCH3b_to_CRSF(CRSF_to_SWITCH3b(input[5])), output[5]);

    OtaUpdateSerializers(smWideOr8ch, OTA4_PACKET_SIZE);
    OtaNonce = 0;
    OtaPackChannelData(&packet, input, true);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected, &packet.std.rc.ch, sizeof(expected));
    TEST_ASSERT_TRUE(OtaUnpackChannelData(&packet, output));
    TEST_ASSERT_TRUE(isArmed);
    TEST_ASSERT_EQUAL_UINT32(N_to_CRSF(CRSF_to_N(input[5], 64), 63), output[5]);
}

#endif
