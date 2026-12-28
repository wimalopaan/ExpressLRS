#undef WMEXTENSION
#define TARGET_RX 1
#define WMCRSF_CHAN_EXT 1
#define WMESPNOW 1
#include "unity.h"
#include "WmFeatures.h"

void wmFeatureMaskIsEmptyWithoutExtensions()
{
    TEST_ASSERT_EQUAL_HEX32(0u, WmFeatures::Mask);
}
