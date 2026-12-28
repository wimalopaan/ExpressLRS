#include "unity.h"
#include "CRSFParameters.h"

#define TARGET_RX 1
#define PLATFORM_ESP32 1
#define WMEXTENSION 1
#define WMCRSF_CHAN_EXT 1
#define WMCRSF_CH_OUT_CONCAT 1
#define WMCRSF_NO_HIGH_CHANNELS 1
#define WMSUMDV3_SWAP 1
#define WMSUMDV3_SWITCH 1
#define WMRGBLED_SWITCH 1
#define WMFILTER32 1
#define WMESCAPE32 1
#define WMESCAPE32_USE_SIMULTANEOUSLY 1
#define WMMULTISWITCH 1
#define WMESPNOW 1
#define WMESPNOW_SLAVE 1
#define WMESPNOW_TELEMETRY_BROADCAST 1
#define WMRXTX_ANALOG 1
#define WMI2C_ADS1015 1

#include "WmFeatureInfo.h"

void wmFeatureMaskReportsRxCapabilities()
{
    TEST_ASSERT_EQUAL_HEX32(0x00001FFBu, WmFeatures::Mask);
    WmFeatureInfo info(WmFeatures::Mask);
    TEST_ASSERT_EQUAL_STRING("0x00001FFB", info.features.value);
}
