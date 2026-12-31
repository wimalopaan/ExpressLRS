#pragma once

#include "common.h"
#include "rxtx_intf.h"

namespace WmRxOutput
{
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)
bool ICACHE_RAM_ATTR bridgeActive();
bool ICACHE_RAM_ATTR copyBridgeChannels(uint32_t *channels, bool inIsr = false, bool *armed = nullptr);
bool ICACHE_RAM_ATTR controlAllowed();
bool ICACHE_RAM_ATTR controlPaired();
bool ICACHE_RAM_ATTR controlOwnsAddress(uint8_t address);
bool controlAddressGeneration(uint8_t address, uint32_t &generation);
void addControlOrigin(uint8_t address);
void ICACHE_RAM_ATTR rfTentative();
void ICACHE_RAM_ATTR rfConnected();
void rfLost();
void setPeer(bool present, uint32_t generation);
void setModel(uint8_t model);
bool setChannels(const uint32_t *channels, bool armed, uint32_t now);
void setExtraChannels(const uint32_t *channels, uint32_t now);
#if defined(WMRX_WEBSOCKET) && defined(PLATFORM_ESP32)
bool connectWebSocket(uint32_t generation);
void disconnectWebSocket();
void addWebSocketOrigin(uint8_t address);
bool webSocketControlPaired();
bool webSocketTimedOut(uint32_t now);
void setWebSocketModel(uint8_t model);
bool setWebSocketChannels(const uint32_t *channels, bool armed, uint32_t now);
void setWebSocketExtraChannels(const uint32_t *channels, uint32_t now);
#endif
#else
static inline bool bridgeActive() { return false; }
static inline bool copyBridgeChannels(uint32_t *, bool = false, bool * = nullptr) { return false; }
#endif

static inline bool ICACHE_RAM_ATTR connected()
{
    return connectionState == ::connected || bridgeActive();
}

static inline bool ICACHE_RAM_ATTR modelMatched()
{
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)
    return (connectionState == ::connected && connectionHasModelMatch) || bridgeActive();
#else
    return connectionHasModelMatch;
#endif
}

static inline bool failsafe()
{
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)
    return !connected();
#else
    return connectionState == disconnected;
#endif
}

static inline bool linkQualityValid()
{
    return bridgeActive() || getLq() != 0;
}
}
