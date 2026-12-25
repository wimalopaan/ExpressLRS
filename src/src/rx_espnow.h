#pragma once

#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX)

#include <atomic>

#if defined(WMESPNOW_SLAVE)
#include "../lib/EspNowLink/EspNowChannelScan.h"
#include "../lib/EspNowLink/EspNowSlaveLink.h"
#else
#include "../lib/EspNowLink/EspNowMasterLink.h"
#endif
#include "../lib/EspNowLink/EspNowEvents.h"
#include "../lib/EspNowRadio/EspNowRadio.h"
#include "CRSFConnector.h"
#include "device.h"

class EspNowConnector final : public CRSFConnector
{
public:
    void forwardMessage(const crsf_header_t *const message) override;
    void start();
    void stop();
    bool stopped() const { return state == State::Stopped; }
    void poll();
    void onDeviceEvent();
    void onReceive(const uint8_t *const mac, const uint8_t *const data, const size_t size);
    void onSent(const bool success);
    void configure(uint8_t channel, uint8_t power);
    uint16_t channelRange() const { return allowedChannels.load(); }
#if defined(WMESPNOW_SLAVE)
    uint8_t activeChannel() const { return lockedChannel.load(); }
#endif
    // Role specific: false if this role must not start the ESP-NOW link.
    static bool enabled();
    // Role specific: selects the RX radio mode at boot; false if the hardware configuration is invalid.
    static bool selectRadioMode();
    // Role specific: called once before the radio setup; false disables the ESP-NOW device.
    static bool initialize();

private:
    enum class State : uint8_t
    {
        Stopped,
        WaitingToStart,
        Ready,
        Recovering,
        Stopping
    };
#if defined(WMESPNOW_SLAVE)
    EspNowSlaveLink link;
    EspNowChannelScan channelScan;
    std::atomic<uint8_t> lockedChannel{0};
    uint32_t channelStarted = 0;
#if defined(WMCRSF_CHAN_EXT)
    uint32_t lastExtendedChannels = 0;
    bool haveExtendedChannels = false;
#endif
    void scanForMaster(uint32_t now);
#else
    EspNowMasterLink link;
    std::set<crsf_addr_e> controlOrigins;
    uint32_t controlGeneration = 0;
    uint8_t controlPeer = EspNowProtocol::NoSlot;
    bool controlPaired = false;
    bool controlActive = false;
#endif
    EspNowRadio radio;
    EspNowEvents events;
    EspNowProtocol::Uid uid{};
    EspNowProtocol::Mac mac{};
    std::array<EspNowProtocol::Mac, EspNowProtocol::MaxSlaves> knownPeers{};
    std::atomic<State> state{State::Stopped};
    std::atomic<uint16_t> allowedChannels{0};
    uint8_t bootChannel = 0;
    uint8_t bootPower = 0;
    uint32_t lastStartAttempt = 0;
    uint32_t lastErrorReport = 0;
    uint32_t reportedErrors = 0;

    bool running() const
    {
        return state == State::Ready;
    }
    void processQueuedEvents();
    void waitForBinding();
    void recoverRadio();
    void restartRadio();
    bool uidChanged() const;
    void applyUidChange();
    void tick();
    void reportErrors();

    // Role specific, implemented in rx_espnow_master.cpp or rx_espnow_slave.cpp.
    void prepareTick();
    void deliver(EspNowProtocol::Frame &frame, uint32_t receivedAt);
    void updateConnection(const uint32_t now);
    void updatePeers();
};

extern EspNowConnector espNow;
extern device_t ESPNOW_device;
#endif
