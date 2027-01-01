#define TARGET_TX 1
#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1
#define WMSUMDV3_SWITCH 1
#define WMMULTISWITCH 1
#define WMESCAPE32 1
#define WMESPNOW 1
#define WMESPNOW_BRIDGE 1
#define WMESPNOW_TELEMETRY_BROADCAST 1
#define WMRXTX_ANALOG 1
#define WMI2C_ADS1015 1
#define WMI2C_PCAL8 1

#include "unity.h"
#include "WmFeatureInfo.h"

void wmFeatureMaskReportsTxCapabilities()
{
    TEST_ASSERT_EQUAL_HEX32(0x00076803u, WmFeatures::Mask);
    WmFeatureInfo info(WmFeatures::Mask);
    TEST_ASSERT_EQUAL_STRING("WM Version", info.version.common.name);
    TEST_ASSERT_EQUAL_STRING("11", info.version.value);
    TEST_ASSERT_EQUAL_STRING("WM Features", info.features.common.name);
    TEST_ASSERT_EQUAL_STRING("0x00076803", info.features.value);
}
