#define WMESPNOW 1
#define WMCRSF_NO_HIGH_CHANNELS 1
#define SerialCRSF BridgeSerialCRSF
#define WmCrsfOutput BridgeCrsfFrames
#define WmRxOutput BridgeCrsfOutput
#include "wm_crsf_frame_fixture.h"

static bool bridgeActiveForTest;
bool BridgeCrsfOutput::bridgeActive() { return bridgeActiveForTest; }

void test_wm_crsf_bridge_preserves_channels_without_high_output()
{
    FrameStream out, in;
    BridgeSerialCRSF serial(out, in);
    uint32_t channels[32];
    for (unsigned i = 0; i < 32; ++i)
        channels[i] = 500 + i;
    OtaNumChannels = 8;
    bridgeActiveForTest = true;
    serial.sendRCFrame(true, false, channels);
    constexpr size_t frameSize = sizeof(crsf_channels_t) + 4;
    TEST_ASSERT_EQUAL_UINT(frameSize, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);
    bridgeActiveForTest = false;
}
