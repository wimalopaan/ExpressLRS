#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRELAY 1

#include "unity.h"
#include "WmFeatures.h"

void wmFeatureMaskReportsTxRelay()
{
    TEST_ASSERT_EQUAL_HEX32(0x00008001u, WmFeatures::Mask);
}
