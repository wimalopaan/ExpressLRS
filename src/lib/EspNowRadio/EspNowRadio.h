#pragma once

#include "../EspNowLink/EspNowProtocol.h"

class EspNowRadio
{
public:
    using ReceiveCallback = void (*)(const uint8_t *const source, const uint8_t *const data, const size_t size);
    using SentCallback = void (*)(const bool success);

    bool start(EspNowProtocol::Mac &mac, const ReceiveCallback receive, const SentCallback sent,
               uint8_t channel, uint8_t txPowerDbm, bool allowChannelFallback = false);
    void stop();
    bool powerOff();
    bool setChannel(uint8_t channel);
    uint8_t channel() const { return wifiChannel; }
    uint8_t firstChannel() const { return wifiFirstChannel; }
    uint8_t lastChannel() const { return wifiLastChannel; }
    // Success means queued; SentCallback reports completion.
    bool send(EspNowProtocol::Packet &packet);
    bool removePeer(const EspNowProtocol::Mac &peer);
    static uint32_t newSession();

private:
    uint8_t wifiChannel = 0;
    uint8_t wifiFirstChannel = 0;
    uint8_t wifiLastChannel = 0;
    bool ensurePeer(const EspNowProtocol::Mac &peer);
};
