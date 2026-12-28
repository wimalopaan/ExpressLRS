#include "unity.h"
#include "CRSFParameters.h"

#define TARGET_RX 1
#define PLATFORM_ESP32 1
#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1
#define WMCRSF_CH_OUT_CONCAT 1
#define WMESPNOW 1
#define WMESPNOW_TELEMETRY_BROADCAST 1

#include "WmFeatures.h"

void wmFeatureMaskReportsRxMasterCapabilities()
{
    TEST_ASSERT_EQUAL_HEX32(0x00004807u, WmFeatures::Mask);
}
