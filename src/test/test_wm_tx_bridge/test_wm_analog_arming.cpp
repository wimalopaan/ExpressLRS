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

    using namespace WmAnalogArming;
    serialState().invalidate();
    wirelessState().invalidate();
    setPolicy(Policy::Remote);
    TEST_ASSERT_FALSE(hasFreshRemote(1000));
    TEST_ASSERT_TRUE(activeArmed(1000));
    TEST_ASSERT_FALSE(remoteDisarmed(1000));
    wirelessState().observe(false, 1000);
    TEST_ASSERT_TRUE(hasFreshRemote(1000));
    TEST_ASSERT_TRUE(remoteDisarmed(1000));
    TEST_ASSERT_FALSE(activeArmed(1000));
    serialState().observe(true, 1001);
    TEST_ASSERT_TRUE(activeArmed(1001));
    TEST_ASSERT_FALSE(remoteDisarmed(1001));
    serialState().invalidate();
    TEST_ASSERT_FALSE(activeArmed(1001));
    setPolicy(Policy::Always);
    TEST_ASSERT_TRUE(activeArmed(1001));
    TEST_ASSERT_TRUE(remoteDisarmed(1001));
    TEST_ASSERT_FALSE(hasFreshRemote(1100));
    TEST_ASSERT_FALSE(remoteDisarmed(1100));
    setPolicy(Policy::Remote);
    serialState().invalidate();
    wirelessState().invalidate();
    const uint32_t generation = remoteGeneration();
    observe(RcInput::Wireless, false, 2000);
    TEST_ASSERT_EQUAL_UINT32(generation + 1, remoteGeneration());
    observe(RcInput::Wireless, false, 2001);
    TEST_ASSERT_EQUAL_UINT32(generation + 1, remoteGeneration());
    observe(RcInput::Serial, true, 2002);
    TEST_ASSERT_EQUAL_UINT32(generation + 2, remoteGeneration());
    serialState().invalidate();
    TEST_ASSERT_FALSE(hasFreshRemote(2003));
    observe(RcInput::Wireless, false, 2003);
    TEST_ASSERT_EQUAL_UINT32(generation + 3, remoteGeneration());
    observe(RcInput::Serial, true, 2004);
    TEST_ASSERT_EQUAL_UINT32(generation + 4, remoteGeneration());
    // No poll occurs during the gap.
    observe(RcInput::Serial, false, 2200);
    TEST_ASSERT_EQUAL_UINT32(generation + 5, remoteGeneration());
    TEST_ASSERT_TRUE(remoteDisarmed(2200));
    TEST_ASSERT_FALSE(extendedFresh(RcInput::Serial, 2200));
    observeExtended(RcInput::Serial, 2200);
    TEST_ASSERT_TRUE(extendedFresh(RcInput::Serial, 3199));
    TEST_ASSERT_FALSE(extendedFresh(RcInput::Serial, 3200));
    observe(RcInput::Wireless, false, 3201);
    TEST_ASSERT_FALSE(extendedFresh(RcInput::Serial, 3201));
    serialState().invalidate();
    wirelessState().invalidate();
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
