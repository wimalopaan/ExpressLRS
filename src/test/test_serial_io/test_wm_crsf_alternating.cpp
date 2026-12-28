#define SerialCRSF AlternatingSerialCRSF
#define WmCrsfOutput AlternatingCrsfOutput
#include "wm_crsf_frame_fixture.h"

void test_wm_crsf_alternates_and_recovers_after_high_channels_expire()
{
    FrameStream out, in;
    AlternatingSerialCRSF serial(out, in);
    uint32_t channels[32];
    for (unsigned i = 0; i < 32; ++i)
        channels[i] = 500 + i;
    OtaNumChannels = 32;
    constexpr size_t frameSize = sizeof(crsf_channels_t) + 4;
    serial.sendRCFrame(true, false, channels);
    serial.sendRCFrame(false, false, channels);
    serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT(2 * frameSize, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);
    checkFrame(out, frameSize, CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, 516, 531);

    out.bytes.clear();
    for (unsigned i = 16; i < 32; ++i)
        channels[i] = CRSF_CHANNEL_VALUE_UNSET;
    serial.sendRCFrame(true, false, channels);
    serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT(2 * frameSize, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);
    checkFrame(out, frameSize, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);
    channels[16] = 516;
    out.bytes.clear();
    serial.sendRCFrame(true, false, channels);
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, 516, CRSF_CHANNEL_VALUE_UNSET & 0x7ff);
}
