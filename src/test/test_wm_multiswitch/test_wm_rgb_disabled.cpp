#define WMEXTENSION 1
#define TARGET_RX 1
#undef WMRGBLED_SWITCH

#include "unity.h"
#include "../../lib/LED/WmRgb.h"

namespace
{
unsigned writes;
void writePixel(int, uint32_t) { ++writes; }
}

void wmRgbDisabledKeepsStandardLedBehavior()
{
    const uint8_t leds[] = {4, 2, 1};
    writes = 0;
    TEST_ASSERT_EQUAL_UINT8(3, WmRgb::statusLedCount(3));
    WmRgb::updateSwitchLeds(leds, 3, writePixel);
    TEST_ASSERT_EQUAL_UINT(0, writes);
    TEST_ASSERT_EQUAL_INT(DURATION_NEVER, WmRgb::connectedUpdateInterval(50));
}
