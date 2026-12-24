#undef WMEXTENSION
#undef TARGET_RX
#undef WMSUMDV3_SWITCH
#undef WMSUMDV3_SWAP
#define WMEXTENSION 1
#define TARGET_RX 1
#define WMSUMDV3_SWITCH 1
#define ChannelData wmTestChannelData

#include <vector>
#include <unity.h>
#include "common.h"
#include "crsf_protocol.h"
#include "rx-serial/SerialSUMD3.h"

uint32_t ChannelData[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS]{};

#include "../../src/rx_wmextension.cpp"
#include "../../src/rx-serial/SerialSUMD3.cpp"

namespace
{
class WmSumdStream final : public Stream
{
public:
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}
    size_t write(uint8_t value) override { bytes.push_back(value); return 1; }
    size_t write(const uint8_t *data, size_t size) override
    {
        bytes.insert(bytes.end(), data, data + size);
        return size;
    }
    std::vector<uint8_t> bytes;
};
}

void test_wm_sumd3_cycle_and_switches()
{
    WmSumdStream out, in;
    MultiSwitch switches;
    SerialSUMD3 sumd(out, in, switches);
    uint32_t channels[32];
    for (unsigned i = 0; i < 32; ++i) channels[i] = 600 + i * 25;

    const uint8_t group0[] = {CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET, 240, 0x5a};
    const uint8_t group1[] = {CRSF_COMMAND_SWITCH, CRSF_SUBCMD_SWITCH_SET, 241, 0xa5};
    switches.decode(group0, sizeof(group0));
    switches.decode(group1, sizeof(group1));
    TEST_ASSERT_EQUAL_INT(DURATION_IMMEDIATELY, sumd.sendRCFrame(false, false, channels));
    TEST_ASSERT_TRUE(out.bytes.empty());

    for (uint8_t code = 2; code <= 5; ++code)
    {
        out.bytes.clear();
        TEST_ASSERT_EQUAL_INT(10, sumd.sendRCFrame(true, false, channels));
        TEST_ASSERT_EQUAL_UINT(41, out.bytes.size());
        TEST_ASSERT_EQUAL_UINT8(0xa8, out.bytes[0]);
        TEST_ASSERT_EQUAL_UINT8(3, out.bytes[1]);
        TEST_ASSERT_EQUAL_UINT8(code, out.bytes[35]);
        TEST_ASSERT_EQUAL_UINT16(CRSF_to_US(channels[0]) << 3,
                                 (uint16_t(out.bytes[3]) << 8) | out.bytes[4]);
        Crc2Byte crc;
        crc.init(16, 0x1021);
        TEST_ASSERT_EQUAL_HEX16(crc.calc(out.bytes.data(), 39, 0),
                                (uint16_t(out.bytes[39]) << 8) | out.bytes[40]);
        if (code == 5)
        {
            const uint8_t expected[] = {0xa5, 0x5a, 0, 0, 0, 0, 0, 0};
            TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out.bytes.data() + 27, sizeof(expected));
        }
    }
    uint8_t extra[3 + CRSF_EXTRA_CHANNELS] = {CRSF_COMMAND_CC, CRSF_SUBCMD_CC_SETCHANNEL_EXT, 2};
    switches.decode(extra, sizeof(extra));
    out.bytes.clear();
    sumd.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT8(2, out.bytes[35]);
    TEST_ASSERT_EQUAL_UINT16(CRSF_to_US(channels[16]) << 3,
                             (uint16_t(out.bytes[3]) << 8) | out.bytes[4]);
}
