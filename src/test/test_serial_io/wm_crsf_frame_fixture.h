#include <cstring>
#include <vector>
#include "unity.h"

static long map(long value, long inMin, long inMax, long outMin, long outMax)
{
    return (value - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

#if !defined(TEST_STANDARD_CRSF)
#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1
#endif
#define TARGET_RX 1
#include "../../src/rx-serial/SerialCRSF.cpp"

class FrameStream final : public Stream
{
public:
    int available() override { return 0; }
    int read() override { return -1; }
    int peek() override { return -1; }
    void flush() override {}
    size_t write(uint8_t value) override { bytes.push_back(value); return 1; }
    size_t write(const uint8_t *data, size_t length) override
    {
        bytes.insert(bytes.end(), data, data + length);
        return length;
    }
    std::vector<uint8_t> bytes;
};

static void checkFrame(const FrameStream &stream, size_t offset, uint8_t type,
                       uint32_t first, uint32_t last)
{
    constexpr size_t frameSize = sizeof(crsf_channels_t) + 4;
    TEST_ASSERT_GREATER_OR_EQUAL_UINT(offset + frameSize, stream.bytes.size());
    const uint8_t *frame = stream.bytes.data() + offset;
    TEST_ASSERT_EQUAL_UINT8(CRSF_SYNC_BYTE, frame[0]);
    TEST_ASSERT_EQUAL_UINT8(CRSF_FRAME_SIZE(sizeof(crsf_channels_t)), frame[1]);
    TEST_ASSERT_EQUAL_UINT8(type, frame[2]);
    crsf_channels_t channels;
    std::memcpy(&channels, frame + 3, sizeof(channels));
    TEST_ASSERT_EQUAL_UINT(first, channels.ch0);
    TEST_ASSERT_EQUAL_UINT(last, channels.ch15);
    TEST_ASSERT_EQUAL_UINT8(crsfRouter.crsf_crc.calc(frame + 2, sizeof(channels) + 1), frame[frameSize - 1]);
}
