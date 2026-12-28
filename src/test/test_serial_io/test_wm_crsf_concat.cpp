#define WMCRSF_CH_OUT_CONCAT 1
#define SerialCRSF ConcatSerialCRSF
#define WmCrsfOutput ConcatCrsfOutput
#include "wm_crsf_frame_fixture.h"

CRSFRouter crsfRouter;
bool crsfBatterySensorDetected = false;
bool crsfBaroSensorDetected = false;
static expresslrs_rf_pref_params_s rfPerf{};
expresslrs_rf_pref_params_s *ExpressLRS_currAirRate_RFperfParams = &rfPerf;

void test_wm_crsf_concatenates_available_frames()
{
    FrameStream out, in;
    ConcatSerialCRSF serial(out, in);
    uint32_t channels[32];
    for (unsigned i = 0; i < 32; ++i)
        channels[i] = 500 + i;
    OtaNumChannels = 32;
    serial.sendRCFrame(false, false, channels);
    TEST_ASSERT_EQUAL_UINT(0, out.bytes.size());
    serial.sendRCFrame(true, false, channels);
    constexpr size_t frameSize = sizeof(crsf_channels_t) + 4;
    TEST_ASSERT_EQUAL_UINT(2 * frameSize, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);
    checkFrame(out, frameSize, CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, 516, 531);

    out.bytes.clear();
    for (unsigned i = 16; i < 32; ++i)
        channels[i] = CRSF_CHANNEL_VALUE_UNSET;
    serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT(frameSize, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500, 515);

    out.bytes.clear();
    OtaNumChannels = 8;
    rfPerf.RXsensitivity = -100;
    linkStats.active_antenna = 0;
    linkStats.uplink_RSSI_1 = 75;
    linkStats.uplink_Link_quality = 50;
    serial.sendRCFrame(true, false, channels);
    TEST_ASSERT_EQUAL_UINT(frameSize, out.bytes.size());
    checkFrame(out, 0, CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 500,
               UINT10_to_CRSF(map(-75, -100, -50, 0, 1023)));
    crsf_channels_t packed;
    std::memcpy(&packed, out.bytes.data() + 3, sizeof(packed));
    TEST_ASSERT_EQUAL_UINT(UINT10_to_CRSF(fmap(50, 0, 100, 0, 1023)), packed.ch14);
}
