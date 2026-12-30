#include <unity.h>
#include <stdint.h>

#include "../../lib/LBT/LbtPendingTx.h"

using namespace LbtPendingTx;

void setUp() {}
void tearDown() {}

static void noCompletionWhenIdle()
{
    State state;
    TEST_ASSERT_FALSE(take(state, 0, false));
    TEST_ASSERT_FALSE(take(state, 0, true));
}

static void completionWaitsForAirtimeAndRunsOnce()
{
    State state;
    start(state, 1000, 500);
    TEST_ASSERT_FALSE(take(state, 1499, false));
    TEST_ASSERT_TRUE(take(state, 1500, false));
    TEST_ASSERT_FALSE(take(state, 2000, true));
}

static void forcedCompletionDoesNotConsumeNextSlot()
{
    State state;
    start(state, 1000, 500);
    TEST_ASSERT_TRUE(take(state, 1100, true));
    TEST_ASSERT_FALSE(take(state, 1100, true));

    start(state, 1100, 500);
    TEST_ASSERT_FALSE(take(state, 1599, false));
    TEST_ASSERT_TRUE(take(state, 1600, false));
}

static void elapsedTimeHandlesMicrosWraparound()
{
    State state;
    start(state, UINT32_MAX - 99, 200);
    TEST_ASSERT_FALSE(take(state, 99, false));
    TEST_ASSERT_TRUE(take(state, 100, false));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(noCompletionWhenIdle);
    RUN_TEST(completionWaitsForAirtimeAndRunsOnce);
    RUN_TEST(forcedCompletionDoesNotConsumeNextSlot);
    RUN_TEST(elapsedTimeHandlesMicrosWraparound);
    return UNITY_END();
}
