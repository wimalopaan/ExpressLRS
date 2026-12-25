#include "unity.h"
#include "../../lib/LED/WmRxBridgeLed.h"
#include "../../src/wm_rx_bridge_state.h"

void test_wm_rx_bridge_rf_priority_is_latched_until_reboot()
{
    WmRxBridgeState state;
    uint32_t channels[WmRxBridgeState::ChannelCount]{};
    state.setPeer(true, 1);
    state.setChannels(channels, false, 10);
    TEST_ASSERT_TRUE(state.active(20, 255, true));

    state.rfTentative();
    TEST_ASSERT_FALSE(state.active(21, 255, true));
    state.rfLost();
    TEST_ASSERT_TRUE(state.active(22, 255, true));
    state.rfTentative();
    state.rfConnected();
    state.rfLost();
    TEST_ASSERT_FALSE(state.controlAllowed());
    TEST_ASSERT_FALSE(state.active(23, 255, true));
    state.setPeer(false, 0);
    state.setPeer(true, 2);
    state.setChannels(channels, false, 24);
    TEST_ASSERT_FALSE(state.active(25, 255, true));
}

void test_wm_rx_bridge_model_timeout_and_new_session()
{
    WmRxBridgeState state;
    uint32_t channels[WmRxBridgeState::ChannelCount]{};
    channels[3] = 900;
    state.setPeer(true, 1);
    state.setChannels(channels, true, UINT32_MAX - 100);
    TEST_ASSERT_FALSE(state.active(UINT32_MAX - 50, 7, true));
    state.setModel(8);
    state.setChannels(channels, true, UINT32_MAX - 40);
    TEST_ASSERT_FALSE(state.active(20, 7, true));
    state.setModel(7);
    TEST_ASSERT_FALSE(state.active(20, 7, true));
    state.setChannels(channels, true, UINT32_MAX - 10);
    TEST_ASSERT_TRUE(state.active(20, 7, true));
    state.setChannels(channels, true, 21);
    TEST_ASSERT_TRUE(state.active(22, 7, true));
    TEST_ASSERT_TRUE(state.armed());
    TEST_ASSERT_EQUAL_UINT32(900, state.data()[3]);
    TEST_ASSERT_FALSE(state.active(100021, 7, true));
    state.setPeer(true, 2);
    state.setChannels(channels, false, 100022);
    TEST_ASSERT_FALSE(state.active(100023, 7, true));
    TEST_ASSERT_TRUE(state.active(100023, 255, true));
    state.setPeer(false, 2);
    TEST_ASSERT_FALSE(state.active(100024, 255, true));
}

void test_wm_rx_bridge_extended_channels_and_origins_expire()
{
    WmRxBridgeState state;
    uint32_t channels[WmRxBridgeState::ChannelCount]{};
    channels[1] = 1234;
    state.setPeer(true, 12);
    state.addOrigin(0xea);
    state.setExtraChannels(channels, 50);
    TEST_ASSERT_TRUE(state.ownsOrigin(0xea));
    TEST_ASSERT_TRUE(state.extraFresh(51));
    TEST_ASSERT_EQUAL_UINT32(1234, state.extraData()[1]);
    TEST_ASSERT_FALSE(state.extraFresh(100050));
    state.setPeer(true, 13);
    TEST_ASSERT_FALSE(state.ownsOrigin(0xea));
    TEST_ASSERT_FALSE(state.extraFresh(51));
}

void test_wm_rx_bridge_led_tracks_pairing_model_rc_and_priority()
{
    using WmRxBridgeLed::State;
    WmRxBridgeState bridge;
    uint32_t channels[WmRxBridgeState::ChannelCount]{};
    const auto display = [&](uint32_t now, bool disconnected, bool binding, bool wifi) {
        return WmRxBridgeLed::select(disconnected, binding, wifi, bridge.acceptsControl(disconnected),
                                     bridge.active(now, 7, disconnected));
    };

    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(0, true, false, false)));
    bridge.setPeer(true, 1);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(1, true, false, false)));
    bridge.setChannels(channels, false, 2);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(3, true, false, false)));
    bridge.setModel(7);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(4, true, false, false)));
    bridge.setChannels(channels, false, 5);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Active), static_cast<int>(display(6, true, false, false)));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(6, false, false, false)));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(6, true, true, false)));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(6, true, false, true)));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(100005, true, false, false)));
    bridge.setModel(8);
    bridge.setChannels(channels, false, 100006);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(100007, true, false, false)));
    bridge.setPeer(false, 2);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(100008, true, false, false)));
    bridge.setPeer(true, 3);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(100009, true, false, false)));
    bridge.rfTentative();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(100010, true, false, false)));
    bridge.rfLost();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Waiting), static_cast<int>(display(100011, true, false, false)));
    bridge.rfConnected();
    bridge.rfLost();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(State::Normal), static_cast<int>(display(100012, true, false, false)));

    TEST_ASSERT_TRUE(WmRxBridgeLed::ledOn(State::Waiting, 0));
    TEST_ASSERT_TRUE(WmRxBridgeLed::ledOn(State::Waiting, 99));
    TEST_ASSERT_FALSE(WmRxBridgeLed::ledOn(State::Waiting, 100));
    TEST_ASSERT_FALSE(WmRxBridgeLed::ledOn(State::Waiting, 999));
    TEST_ASSERT_TRUE(WmRxBridgeLed::ledOn(State::Waiting, 1000));
    TEST_ASSERT_TRUE(WmRxBridgeLed::ledOn(State::Active, 500));
    TEST_ASSERT_FALSE(WmRxBridgeLed::ledOn(State::Normal, 0));
}
