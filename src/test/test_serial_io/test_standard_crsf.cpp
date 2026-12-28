#define TEST_STANDARD_CRSF 1
#define SerialCRSF StandardSerialCRSF
#define WmCrsfOutput StandardCrsfOutput
#include "wm_crsf_frame_fixture.h"

void test_standard_crsf_sends_only_sixteen_channels()
{
    FrameStream out, in;
    StandardSerialCRSF serial(out, in);
    uint32_t channels[16];
    for (unsigned i = 0; i < 16; ++i)
        channels[i] = 500 + i;
    OtaNumChannels = 16;
    serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT(sizeof(crsf_channels_t) + 4, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);
}
