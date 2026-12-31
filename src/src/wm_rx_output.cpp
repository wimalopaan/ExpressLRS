#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)

#include "wm_rx_output.h"
#include "wm_rx_bridge_state.h"
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
#include "wm_rx_control_state.h"
#endif

#include "OTA.h"
#include "config.h"
#if defined(PLATFORM_ESP32)
#include <esp_timer.h>
#endif

extern RxConfig config;

namespace
{
#if defined(PLATFORM_ESP32)
portMUX_TYPE bridgeMux = portMUX_INITIALIZER_UNLOCKED;
#endif
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
WmRxControlState control;
WmRxBridgeState &bridge = control.bridgeState();
#else
WmRxBridgeState bridge;
#endif

uint32_t ICACHE_RAM_ATTR lockBridge(bool inIsr)
{
#if defined(PLATFORM_ESP32)
    if (inIsr)
    {
        portENTER_CRITICAL_ISR(&bridgeMux);
    }
    else
    {
        portENTER_CRITICAL(&bridgeMux);
    }
    return 0;
#else
    (void)inIsr;
    return xt_rsil(15);
#endif
}

void ICACHE_RAM_ATTR unlockBridge(bool inIsr, uint32_t saved)
{
#if defined(PLATFORM_ESP32)
    (void)saved;
    if (inIsr)
    {
        portEXIT_CRITICAL_ISR(&bridgeMux);
    }
    else
    {
        portEXIT_CRITICAL(&bridgeMux);
    }
#else
    (void)inIsr;
    xt_wsr_ps(saved);
#endif
}

bool ICACHE_RAM_ATTR inIsrContext()
{
#if defined(PLATFORM_ESP32)
    return xPortInIsrContext();
#else
    return false;
#endif
}

uint32_t ICACHE_RAM_ATTR bridgeTime()
{
#if defined(PLATFORM_ESP32)
    return uint32_t(esp_timer_get_time());
#else
    return micros();
#endif
}

bool ICACHE_RAM_ATTR activeLocked()
{
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    return control.active(bridgeTime(), config.GetModelId(), connectionState == disconnected);
#else
    return bridge.active(bridgeTime(), config.GetModelId(), connectionState == disconnected);
#endif
}
}

namespace WmRxOutput
{
bool ICACHE_RAM_ATTR bridgeActive()
{
    const bool isr = inIsrContext();
    const uint32_t saved = lockBridge(isr);
    const bool active = activeLocked();
    unlockBridge(isr, saved);
    return active;
}

bool ICACHE_RAM_ATTR copyBridgeChannels(uint32_t *const channels, bool inIsr, bool *const armed)
{
    const uint32_t saved = lockBridge(inIsr);
    const bool active = activeLocked();
    if (active)
    {
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
        const WmRxBridgeState &source = control.selected();
#else
        const WmRxBridgeState &source = bridge;
#endif
        for (unsigned i = 0; i < WmRxBridgeState::ChannelCount; ++i)
            channels[i] = source.data()[i];
        const bool extraFresh = source.extraFresh(bridgeTime());
        for (unsigned i = WmRxBridgeState::ChannelCount; i < CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS; ++i)
            channels[i] = extraFresh ? source.extraData()[i - WmRxBridgeState::ChannelCount] : CRSF_CHANNEL_VALUE_UNSET;
        if (armed)
            *armed = source.armed();
    }
    unlockBridge(inIsr, saved);
    return active;
}

bool ICACHE_RAM_ATTR controlAllowed()
{
    const bool isr = inIsrContext();
    const uint32_t saved = lockBridge(isr);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    const bool allowed = control.controlAllowed();
#else
    const bool allowed = bridge.controlAllowed();
#endif
    unlockBridge(isr, saved);
    return allowed;
}

bool ICACHE_RAM_ATTR controlPaired()
{
    const bool isr = inIsrContext();
    const uint32_t saved = lockBridge(isr);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    const bool paired = control.acceptsBridge(connectionState == disconnected);
#else
    const bool paired = bridge.acceptsControl(connectionState == disconnected);
#endif
    unlockBridge(isr, saved);
    return paired;
}

bool ICACHE_RAM_ATTR controlOwnsAddress(uint8_t address)
{
    const bool isr = inIsrContext();
    const uint32_t saved = lockBridge(isr);
    const bool owns =
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
        control.ownsOrigin(address, connectionState == disconnected);
#else
        bridge.acceptsControl(connectionState == disconnected) && bridge.ownsOrigin(address);
#endif
    unlockBridge(isr, saved);
    return owns;
}

bool controlAddressGeneration(uint8_t address, uint32_t &generation)
{
    const bool isr = inIsrContext();
    const uint32_t saved = lockBridge(isr);
    const bool owns =
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
        control.acceptsBridge(connectionState == disconnected)
#else
        bridge.acceptsControl(connectionState == disconnected)
#endif
        && bridge.ownsOrigin(address);
    if (owns)
        generation = bridge.generation();
    unlockBridge(isr, saved);
    return owns;
}

void addControlOrigin(uint8_t address)
{
    const uint32_t saved = lockBridge(false);
    bridge.addOrigin(address);
    unlockBridge(false, saved);
}

void ICACHE_RAM_ATTR rfTentative()
{
    const uint32_t saved = lockBridge(true);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    control.rfTentative();
#else
    bridge.rfTentative();
#endif
    unlockBridge(true, saved);
}

void ICACHE_RAM_ATTR rfConnected()
{
    const uint32_t saved = lockBridge(false);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    control.rfConnected();
#else
    bridge.rfConnected();
#endif
    unlockBridge(false, saved);
}

void rfLost()
{
    const uint32_t saved = lockBridge(false);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    control.rfLost();
#else
    bridge.rfLost();
#endif
    unlockBridge(false, saved);
}

void setPeer(bool present, uint32_t generation)
{
    const uint32_t saved = lockBridge(false);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
    if (present)
        control.bridgePaired();
#endif
    bridge.setPeer(present, generation);
    unlockBridge(false, saved);
}

void setModel(uint8_t model)
{
    const uint32_t saved = lockBridge(false);
    bridge.setModel(model);
    unlockBridge(false, saved);
}

bool setChannels(const uint32_t *channels, bool armed, uint32_t now)
{
    const uint32_t saved = lockBridge(false);
    bridge.setChannels(channels, armed, now);
    const bool active = activeLocked()
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
        && !control.hasWebSocket()
#endif
        ;
    const bool armedChanged = active && isArmed != armed;
    if (active)
        isArmed = armed;
    unlockBridge(false, saved);
    return armedChanged;
}

void setExtraChannels(const uint32_t *channels, uint32_t now)
{
    const uint32_t saved = lockBridge(false);
    bridge.setExtraChannels(channels, now);
    unlockBridge(false, saved);
}

#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
bool connectWebSocket(uint32_t generation)
{
    const uint32_t saved = lockBridge(false);
    const bool accepted = control.connectWebSocket(generation, isArmed);
    unlockBridge(false, saved);
    return accepted;
}

void disconnectWebSocket()
{
    const uint32_t saved = lockBridge(false);
    control.disconnectWebSocket(isArmed, connectionState == disconnected);
    unlockBridge(false, saved);
}

void addWebSocketOrigin(uint8_t address)
{
    const uint32_t saved = lockBridge(false);
    control.webSocketState().addOrigin(address);
    unlockBridge(false, saved);
}

bool webSocketControlPaired()
{
    const bool isr = inIsrContext();
    const uint32_t saved = lockBridge(isr);
    const bool accepted = control.acceptsWebSocket(connectionState == disconnected);
    unlockBridge(isr, saved);
    return accepted;
}

bool webSocketTimedOut(uint32_t now)
{
    const uint32_t saved = lockBridge(false);
    const bool timedOut = control.expireWebSocket(now);
    unlockBridge(false, saved);
    return timedOut;
}

void setWebSocketModel(uint8_t model)
{
    const uint32_t saved = lockBridge(false);
    control.webSocketState().setModel(model);
    unlockBridge(false, saved);
}

bool setWebSocketChannels(const uint32_t *channels, bool armed, uint32_t now)
{
    const uint32_t saved = lockBridge(false);
    if (!control.expireWebSocket(now))
        control.setWebSocketChannels(channels, armed, now, config.GetModelId(), connectionState == disconnected);
    const bool active = activeLocked() && control.hasWebSocket();
    const bool armedChanged = active && isArmed != armed;
    if (active)
        isArmed = armed;
    unlockBridge(false, saved);
    return armedChanged;
}

void setWebSocketExtraChannels(const uint32_t *channels, uint32_t now)
{
    const uint32_t saved = lockBridge(false);
    control.webSocketState().setExtraChannels(channels, now);
    unlockBridge(false, saved);
}
#endif
}
#endif
