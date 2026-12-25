#include <unity.h>

#include "../../lib/ADC/WmAnalogArming.h"

void analogArmingRequiresFreshSerialStatus()
{
    WmAnalogArming::SourceState state;
    TEST_ASSERT_TRUE(state.armed(0));
    state.observe(false, 10);
    TEST_ASSERT_FALSE(state.armed(10));
    TEST_ASSERT_FALSE(state.armed(109));
    TEST_ASSERT_TRUE(state.armed(110));
    TEST_ASSERT_TRUE(state.armed(111));
    state.observe(false, 112);
    TEST_ASSERT_FALSE(state.armed(112));
    state.observe(true, 113);
    TEST_ASSERT_TRUE(state.armed(113));
}

void analogArmingHandlesClockWrapAndStaleStatus()
{
    WmAnalogArming::SourceState state;
    state.observe(false, UINT32_MAX - 30);
    TEST_ASSERT_FALSE(state.armed(20));
    TEST_ASSERT_TRUE(state.armed(70));
    TEST_ASSERT_TRUE(state.armed(0x80000000U - 30));
    state.observe(false, 0x7ffffff0U);
    TEST_ASSERT_FALSE(state.armed(0x80000010U));
    TEST_ASSERT_TRUE(state.armed(0x80000054U));
}
