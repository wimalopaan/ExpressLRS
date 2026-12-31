#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX)

#include "rx_espnow.h"
#if defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
#include "wm_rx_websocket.h"
#endif

#include <cstring>

#include "common.h"
#include "config.h"
#include "logging.h"
#if !defined(WMESPNOW_SLAVE)
#include "wm_rx_output.h"
#endif

extern RxConfig config;

EspNowConnector espNow;

namespace
{
bool initializeDevice()
{
    if (!EspNowConnector::initialize())
        return false;
    const auto &settings = config.GetEspNowSettings();
    espNow.configure(settings.configuredChannel(), settings.configuredPower());
    return true;
}

int startDevice()
{
    if (!EspNowConnector::enabled())
        return DURATION_NEVER;
    espNow.start();
    return DURATION_IMMEDIATELY;
}

int eventDevice()
{
    espNow.onDeviceEvent();
    return DURATION_IGNORE;
}

int timeoutDevice()
{
    espNow.poll();
    return DURATION_IMMEDIATELY;
}

void onRadioReceived(const uint8_t *const mac, const uint8_t *const data, const size_t size)
{
    espNow.onReceive(mac, data, size);
}

void onRadioSent(const bool success)
{
    espNow.onSent(success);
}
} // namespace

device_t ESPNOW_device = {
    .initialize = initializeDevice,
    .start = startDevice,
    .event = eventDevice,
    .timeout = timeoutDevice,
    .subscribe = EVENT_ENTER_BIND_MODE | EVENT_EXIT_BIND_MODE | EVENT_CONFIG_UID_CHANGED | EVENT_CONNECTION_CHANGED,
};

void EspNowConnector::forwardMessage(const crsf_header_t *const message)
{
    if (!running() || message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
        return;
    const auto *data = reinterpret_cast<const uint8_t *>(message);
    const size_t size = size_t(message->frame_size) + 2;
    if (!EspNowProtocol::validFrame(data, size))
    {
        ERRLN("ESP-NOW invalid outgoing CRSF frame");
        return;
    }
#if !defined(WMESPNOW_SLAVE)
    if (!link.allowsDownlink(message->type) && !WmRxOutput::controlPaired())
        return;
    if (message->type >= CRSF_FRAMETYPE_DEVICE_PING)
    {
        uint32_t generation;
        const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
        if (WmRxOutput::controlAddressGeneration(extended->dest_addr, generation))
        {
            events.pushControlFrame(generation, data, size);
            return;
        }
    }
#endif
    events.pushFrame(data, size);
}

void EspNowConnector::onReceive(const uint8_t *const source, const uint8_t *const data, const size_t size)
{
    if (running())
        events.pushReceived(source, micros(), data, size);
}

void EspNowConnector::onSent(const bool success)
{
    if (running())
        events.pushSent(micros(), success);
}

void EspNowConnector::configure(const uint8_t channel, const uint8_t power)
{
    bootChannel = channel;
    bootPower = power;
}

void EspNowConnector::start()
{
    if (!enabled())
        return;
    lastStartAttempt = millis();
    if (running())
        return;
    state = State::WaitingToStart;
    if (connectionState > MODE_STATES)
    {
        state = State::Stopped;
        return;
    }
    if (!config.GetIsBound() || InBindingMode)
        return;
    std::memcpy(uid.data(), config.GetUID(), uid.size());
    const bool started = radio.start(mac, onRadioReceived, onRadioSent, bootChannel, bootPower);
    allowedChannels = (uint16_t(radio.firstChannel()) << 8) | radio.lastChannel();
    if (!started)
        return;
    events.clear();
    knownPeers = {};
    for (uint8_t i = 0; i < EspNowProtocol::MaxSlaves; ++i)
        removeDevice(static_cast<crsf_addr_e>(EspNowProtocol::slaveAddress(i)));
    const uint32_t now = micros();
    link.reset(uid, mac, EspNowRadio::newSession(), now);
#if defined(WMESPNOW_SLAVE)
    channelStarted = now;
    channelScan.reset(now, radio.channel());
#endif
    reportedErrors = 0;
    state = State::Ready;
#if defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
    WmRxWebSocket::start(radio.channel());
#endif
}

void EspNowConnector::stop()
{
#if defined(WMESPNOW_SLAVE)
    lockedChannel = 0;
#endif
    if (running())
    {
        state = State::Stopping;
#if defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
        WmRxWebSocket::stop();
#endif
        radio.stop();
    }
    state = State::Stopped;
#if !defined(WMESPNOW_SLAVE)
    link.setControlAllowed(false);
    updateConnection(micros());
#endif
}

void EspNowConnector::poll()
{
    switch (state)
    {
    case State::Stopped:
    case State::Stopping:
        return;
    case State::WaitingToStart:
        if (uint32_t(millis() - lastStartAttempt) >= 1000)
            start();
        return;
    case State::Recovering:
        if (uint32_t(millis() - lastStartAttempt) >= 1000)
            recoverRadio();
        return;
    case State::Ready:
#if defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
        updateConnection(micros());
        WmRxWebSocket::poll();
#endif
        if (connectionState > MODE_STATES)
            return;
        if (InBindingMode || !config.GetIsBound())
        {
            waitForBinding();
            return;
        }
        if (uidChanged())
            applyUidChange();
        processQueuedEvents();
        if (link.sendTimedOut(micros()))
        {
            ERRLN("ESP-NOW send completion timed out; restarting radio and discarding queued frames");
            restartRadio();
            return;
        }
        tick();
        return;
    }
}

void EspNowConnector::onDeviceEvent()
{
    if (state == State::Stopped)
        return;
    if (connectionState > MODE_STATES)
    {
        stop();
        return;
    }
    if (state == State::Recovering)
        return;
    if (InBindingMode || !config.GetIsBound())
    {
        if (running())
            waitForBinding();
        return;
    }
    if (state == State::WaitingToStart)
        start();
    else if (uidChanged())
        applyUidChange();
}

void EspNowConnector::processQueuedEvents()
{
    EspNowEvents::Event event;
    for (unsigned n = 0; n < 32 && events.pop(event); ++n)
    {
        switch (event.type)
        {
        case EspNowEvents::Type::Frame:
            if (!link.enqueue(event.data.data(), event.size))
                ERRLN("ESP-NOW frame could not be queued");
            break;
        case EspNowEvents::Type::ControlFrame:
#if !defined(WMESPNOW_SLAVE)
            if (event.time == link.controlGeneration() && WmRxOutput::controlPaired())
            {
                if (!link.enqueueForControl(event.data.data(), event.size))
                    ERRLN("ESP-NOW frame could not be queued for control");
            }
            else
                ERRLN("ESP-NOW discarded frame from an expired control session");
#endif
            break;
        case EspNowEvents::Type::Received:
#if defined(WMESPNOW_SLAVE)
            // Drop callbacks queued before the latest retune.
            if (uint32_t(micros() - channelStarted) < EspNowChannelScan::DwellUs &&
                int32_t(event.time - channelStarted) < 0)
                break;
#endif
            link.receive(event.source, event.data.data(), event.size, event.time);
            break;
        case EspNowEvents::Type::Sent:
            link.sent(event.time, event.success);
            break;
        }
        updateConnection(micros());
        EspNowProtocol::Frame frame;
        while (link.popFrame(frame))
            deliver(frame, event.time);
    }
}

void EspNowConnector::waitForBinding()
{
    stop();
    state = State::WaitingToStart;
    lastStartAttempt = millis();
    link.reset(uid, mac, EspNowRadio::newSession(), micros());
    updateConnection(micros());
}

void EspNowConnector::recoverRadio()
{
    // Send callbacks carry no transaction ID. Stop Wi-Fi before accepting callbacks for a new session.
    const bool poweredOff = radio.powerOff();
    lastStartAttempt = millis();
    if (poweredOff)
        state = State::WaitingToStart;
}

void EspNowConnector::restartRadio()
{
    state = State::Recovering;
#if defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
    WmRxWebSocket::stop();
#endif
    const uint32_t now = micros();
    link.reset(uid, mac, EspNowRadio::newSession(), now);
    updateConnection(now);
    radio.stop();
    recoverRadio();
}

bool EspNowConnector::uidChanged() const
{
    return std::memcmp(uid.data(), config.GetUID(), uid.size()) != 0;
}

void EspNowConnector::applyUidChange()
{
    if (!link.sending())
    {
        std::memcpy(uid.data(), config.GetUID(), uid.size());
        link.reset(uid, mac, EspNowRadio::newSession(), micros());
    }
}

void EspNowConnector::tick()
{
    const uint32_t now = micros();
    link.expire(now);
    updateConnection(now);
#if defined(WMESPNOW_SLAVE)
    scanForMaster(now);
    if (!running())
        return;
#endif
    updatePeers();
    prepareTick();
    EspNowProtocol::Packet packet;
    if (!uidChanged() && link.tick(now, packet) && !radio.send(packet))
        link.sent(micros(), false);
    reportErrors();
}

void EspNowConnector::reportErrors()
{
    const uint32_t totalErrors = events.dropped() + link.errors();
    if (totalErrors != reportedErrors && uint32_t(millis() - lastErrorReport) >= 1000)
    {
        ERRLN("ESP-NOW dropped/invalid/failed packets: %u", totalErrors);
        reportedErrors = totalErrors;
        lastErrorReport = millis();
    }
}
#endif
