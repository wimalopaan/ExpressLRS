#pragma once

#include "wm_rx_bridge_state.h"

// Access must be serialized by the caller.
class WmRxControlState
{
public:
    bool connectWebSocket(uint32_t generation, bool armed)
    {
        if (webSocketConnected || (armed && !webSocketRecoveryAllowed))
            return false;
        webSocketConnected = true;
        webSocketTimedOut = false;
        webSocketWaitingForDisarm = armed;
        webSocketRecoveryAllowed = false;
        webSocket.setPeer(true, generation);
        return true;
    }

    void disconnectWebSocket(bool armed, bool rfDisconnected)
    {
        webSocketRecoveryAllowed = webSocketConnected && armed && webSocket.acceptsControl(rfDisconnected) &&
                                   (webSocket.armed() || webSocketWaitingForDisarm);
        webSocketConnected = false;
        webSocketWaitingForDisarm = false;
        webSocket.setPeer(false, 0);
        bridge.invalidateChannels();
    }

    void bridgePaired() { webSocketRecoveryAllowed = false; }

    void setWebSocketChannels(const uint32_t *channels, bool armed, uint32_t now,
                              uint8_t expectedModel, bool rfDisconnected)
    {
        if (webSocketWaitingForDisarm && armed)
            return;
        webSocket.setChannels(channels, armed, now);
        if (webSocketWaitingForDisarm && webSocket.active(now, expectedModel, rfDisconnected))
            webSocketWaitingForDisarm = false;
    }

    bool hasWebSocket() const { return webSocketConnected; }
    bool expireWebSocket(uint32_t now)
    {
        if (webSocketConnected && webSocket.rcTimedOut(now))
            webSocketTimedOut = true;
        return webSocketTimedOut;
    }
    inline __attribute__((always_inline)) bool controlAllowed() const { return !webSocketConnected && bridge.controlAllowed(); }
    inline __attribute__((always_inline)) bool acceptsBridge(bool rfDisconnected) const
    {
        return !webSocketConnected && bridge.acceptsControl(rfDisconnected);
    }
    inline __attribute__((always_inline)) bool acceptsWebSocket(bool rfDisconnected) const
    {
        return webSocketConnected && !webSocketTimedOut && webSocket.acceptsControl(rfDisconnected);
    }
    inline __attribute__((always_inline)) bool ownsOrigin(uint8_t address, bool rfDisconnected) const
    {
        return (acceptsBridge(rfDisconnected) && bridge.ownsOrigin(address)) ||
               (acceptsWebSocket(rfDisconnected) && webSocket.ownsOrigin(address));
    }
    inline __attribute__((always_inline)) bool active(uint32_t now, uint8_t expectedModel, bool rfDisconnected) const
    {
        return !(webSocketConnected && (webSocketTimedOut || webSocketWaitingForDisarm)) &&
               selected().active(now, expectedModel, rfDisconnected);
    }

    WmRxBridgeState &bridgeState() { return bridge; }
    WmRxBridgeState &webSocketState() { return webSocket; }
    inline __attribute__((always_inline)) const WmRxBridgeState &selected() const { return webSocketConnected ? webSocket : bridge; }

    inline __attribute__((always_inline)) void rfTentative() { webSocketRecoveryAllowed = false; bridge.rfTentative(); webSocket.rfTentative(); }
    inline __attribute__((always_inline)) void rfConnected() { bridge.rfConnected(); webSocket.rfConnected(); }
    inline __attribute__((always_inline)) void rfLost() { bridge.rfLost(); webSocket.rfLost(); }

private:
    WmRxBridgeState bridge;
    WmRxBridgeState webSocket;
    bool webSocketConnected = false;
    bool webSocketTimedOut = false;
    bool webSocketWaitingForDisarm = false;
    bool webSocketRecoveryAllowed = false;
};
