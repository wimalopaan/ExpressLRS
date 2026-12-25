#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMESPNOW)

#include "WmTxEspNow.h"

#include <atomic>
#include <cstring>

#include "CRSFParser.h"
#include "CRSFRouter.h"
#include "EspNowChannelScan.h"
#include "EspNowEvents.h"
#include "EspNowMasterLink.h"
#include "EspNowRadio.h"
#include "EspNowSlaveLink.h"
#include "WmTxBridgeEndpoint.h"
#include "WmTxInputArbiter.h"
#include "WmTxRadioMode.h"
#include "common.h"
#include "devWIFI.h"
#include "logging.h"
#include "options.h"
#if defined(WMRXTX_ANALOG)
#include "WmAnalogArming.h"
#endif

#ifndef WMTX_ESPNOW_CHANNEL
#define WMTX_ESPNOW_CHANNEL 1
#endif
#ifndef WMTX_ESPNOW_TX_DBM
#define WMTX_ESPNOW_TX_DBM 10
#endif

static_assert(WMTX_ESPNOW_CHANNEL >= 1 && WMTX_ESPNOW_CHANNEL <= 13, "Invalid TX ESP-NOW channel");
static_assert(WMTX_ESPNOW_TX_DBM >= 2 && WMTX_ESPNOW_TX_DBM <= 20, "Invalid TX ESP-NOW power");

extern Stream *TxUSB;
extern bool webserverPreventAutoStart;

#if defined(WMRXTX_ANALOG)
WmTxBridge::StartupSelection WmTxEspNow::startup;
std::atomic<bool> WmTxEspNow::analogReady{false};
std::atomic<uint32_t> WmTxEspNow::wirelessRcMicros{0};
#endif

namespace
{
using namespace EspNowProtocol;
using WmTxBridge::Input;
using WmTxBridge::RadioMode;

RadioMode radioMode = RadioMode::Invalid;
WmTxBridge::InputArbiter input;
void (*connectedCallback)() = nullptr;
void (*disconnectedCallback)() = nullptr;

class BridgeSerialConnector final : public CRSFConnector
{
public:
    uint8_t GetMaxPacketBytes() const override
    {
#if defined(PLATFORM_ESP32_S3)
#if ESP_ARDUINO_VERSION <= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        return CRSF_MAX_PACKET_LEN >= 64 ? 63 : CRSF_MAX_PACKET_LEN;
#endif
#endif
        return CRSF_MAX_PACKET_LEN;
    }

    void forwardMessage(const crsf_header_t *message) override
    {
        const auto size = size_t(message->frame_size) + CRSF_FRAME_NOT_COUNTED_BYTES;
        if (TxUSB->write(reinterpret_cast<const uint8_t *>(message), size) != size)
            ERRLN("TX ESP-NOW USB output truncated");
    }
};

BridgeSerialConnector bridgeSerial;
WmTxBridgeEndpoint bridgeEndpoint;

class TxEspNow final : public CRSFConnector
{
public:
    void start();
    void poll();
    void receive(const uint8_t *source, const uint8_t *data, size_t size);
    void sent(bool success);
    void serialReceived(uint8_t frameType);
    bool stopped() const { return radioStopped.load(); }
    bool bridgeConnected() const { return peerConnected.load(); }

    bool forwardsTo(crsf_addr_e address) override
    {
        return ready && input.active() == Input::EspNow && CRSFConnector::forwardsTo(address);
    }

    void forwardMessage(const crsf_header_t *message) override
    {
        if (!ready || WmTxEspNow::bridgeMode() || input.active() != Input::EspNow)
            return;
        const auto *data = reinterpret_cast<const uint8_t *>(message);
        const size_t size = size_t(message->frame_size) + 2;
        if (!validFrame(data, size))
        {
            ERRLN("TX ESP-NOW invalid outgoing frame");
            return;
        }
        events.pushFrame(data, size);
    }

private:
    EspNowMasterLink master{Profile::Tx};
    EspNowSlaveLink slave{Profile::Tx};
    EspNowRadio radio;
    EspNowEvents events;
    EspNowChannelScan channelScan;
    CRSFParser usbParser{false, true};
    Uid uid{};
    Mac mac{};
    Mac knownPeer{};
    std::atomic<bool> ready{false};
    std::atomic<bool> radioStopped{true};
    std::atomic<bool> peerConnected{false};
    bool recovering = false;
    uint32_t lastStart = 0;
    uint32_t channelStarted = 0;
    uint32_t lastWirelessFrame = 0;
    uint32_t lastErrorReport = 0;
    uint32_t reportedErrors = 0;

    void stop();
    void resetLink(uint32_t now);
    void processEvents();
    void processFrame(Frame &frame);
    void readUsb();
    void tick();
    void expireInput();
    void reportErrors();
};

TxEspNow bridge;

void onReceive(const uint8_t *source, const uint8_t *data, size_t size)
{
    bridge.receive(source, data, size);
}

void onSent(bool success)
{
    bridge.sent(success);
}

void TxEspNow::receive(const uint8_t *source, const uint8_t *data, size_t size)
{
    if (ready)
        events.pushReceived(source, micros(), data, size);
}

void TxEspNow::sent(bool success)
{
    if (ready)
        events.pushSent(micros(), success);
}

void TxEspNow::resetLink(uint32_t now)
{
    const uint32_t session = EspNowRadio::newSession();
    if (WmTxEspNow::bridgeMode())
    {
        usbParser.Reset();
        master.reset(uid, mac, session, now);
    }
    else
    {
        slave.reset(uid, mac, session, now);
        channelStarted = now;
        channelScan.reset(now, radio.channel());
    }
}

void TxEspNow::start()
{
    lastStart = millis();
    if (ready || connectionState > noCrossfire || InBindingMode || !firmwareOptions.hasUID)
        return;
    if (recovering)
    {
        if (!radio.powerOff())
            return;
        recovering = false;
    }
    std::memcpy(uid.data(), firmwareOptions.uid, uid.size());
    radioStopped = false;
    if (!radio.start(mac, onReceive, onSent, WMTX_ESPNOW_CHANNEL, WMTX_ESPNOW_TX_DBM,
                     !WmTxEspNow::bridgeMode()))
    {
        radioStopped = true;
        return;
    }
    events.clear();
    knownPeer = {};
    resetLink(micros());
    reportedErrors = 0;
    ready = true;
}

void TxEspNow::stop()
{
    peerConnected.store(false);
    if (ready.load())
    {
        ready = false;
        radio.stop();
    }
    radioStopped = true;
#if defined(WMRXTX_ANALOG)
    if (WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Wireless)
    {
        WmTxEspNow::wirelessRcMicros.store(0);
        WmAnalogArming::wirelessState().observe(true, 0);
    }
#endif
    if (input.active() == Input::EspNow)
    {
        input.disconnected(Input::EspNow);
#if !defined(WMRXTX_ANALOG)
        if (connectionState <= noCrossfire && !InBindingMode && disconnectedCallback)
            disconnectedCallback();
#endif
    }
}

void TxEspNow::serialReceived(const uint8_t frameType)
{
    const Input previous = input.active();
#if defined(WMRXTX_ANALOG)
    constexpr bool analog = true;
#else
    constexpr bool analog = false;
#endif
    if (input.acceptSerial(frameType, analog, millis()) && previous == Input::EspNow)
        slave.discardOutgoing();
}

void TxEspNow::processFrame(Frame &frame)
{
    if (WmTxEspNow::bridgeMode())
    {
        if (TxUSB->write(frame.data.data(), frame.size) != frame.size)
            ERRLN("TX ESP-NOW USB output truncated");
        return;
    }
#if defined(WMRXTX_ANALOG)
    const auto source = WmTxEspNow::startup.source.load();
    const bool baseChannels = frame.data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    if (source == WmTxBridge::StartupSource::Waiting)
    {
        if (!baseChannels || !slave.connected(micros()) ||
            !WmTxEspNow::startup.acceptWireless(millis()))
            return;
    }
    else if (source != WmTxBridge::StartupSource::Unrestricted &&
             source != WmTxBridge::StartupSource::Wireless)
        return;
    if (source == WmTxBridge::StartupSource::Wireless && !slave.connected(micros()))
        return;
    if (source == WmTxBridge::StartupSource::Unrestricted &&
        frame.data[2] < CRSF_FRAMETYPE_DEVICE_PING)
        return;
#endif
    const uint32_t now = millis();
    bool preserveChannels = false;
#if defined(WMRXTX_ANALOG)
    preserveChannels = WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Wireless;
#endif
    if (!input.acceptWireless(frame.data[2], preserveChannels, now))
        return;
    lastWirelessFrame = now;
    webserverPreventAutoStart = true;
#if !defined(WMRXTX_ANALOG)
    if (connectionState == noCrossfire && connectedCallback)
        connectedCallback();
#endif
    crsfRouter.processMessage(this, reinterpret_cast<crsf_header_t *>(frame.data.data()));
#if defined(WMRXTX_ANALOG)
    if (baseChannels && WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Wireless)
    {
        const uint32_t received = micros();
        WmTxEspNow::wirelessRcMicros.store(received ? received : UINT32_MAX);
    }
#endif
}

void TxEspNow::processEvents()
{
    EspNowEvents::Event event;
    for (unsigned count = 0; count < 32 && events.pop(event); ++count)
    {
        if (event.type == EspNowEvents::Type::Received)
        {
            if (!WmTxEspNow::bridgeMode() &&
                int32_t(event.time - channelStarted) < 0)
                continue;
            if (WmTxEspNow::bridgeMode())
                master.receive(event.source, event.data.data(), event.size, event.time);
            else
                slave.receive(event.source, event.data.data(), event.size, event.time);
        }
        else if (event.type == EspNowEvents::Type::Sent)
        {
            if (WmTxEspNow::bridgeMode())
                master.sent(event.time, event.success);
            else
                slave.sent(event.time, event.success);
        }
        else if (!WmTxEspNow::bridgeMode() && input.active() == Input::EspNow)
            slave.enqueue(event.data.data(), event.size);

        Frame frame;
        while (WmTxEspNow::bridgeMode() ? master.popFrame(frame) : slave.popFrame(frame))
            processFrame(frame);
    }
}

void TxEspNow::readUsb()
{
    uint8_t data[CRSF_MAX_PACKET_LEN];
    const int available = TxUSB->available();
    if (available <= 0)
        return;
    const size_t count = TxUSB->readBytes(data, std::min(available, int(sizeof(data))));
    usbParser.processBytes(nullptr, data, count, [this](const crsf_header_t *message) {
        const auto *bytes = reinterpret_cast<const uint8_t *>(message);
        const size_t size = size_t(message->frame_size) + 2;
        if (message->type >= CRSF_FRAMETYPE_DEVICE_PING &&
            message->frame_size >= CRSF_EXT_FRAME_SIZE(0))
        {
            const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
            if (extended->dest_addr == CRSF_ADDRESS_ESPNOW_BRIDGE ||
                (extended->dest_addr == CRSF_ADDRESS_BROADCAST &&
                 message->type == CRSF_FRAMETYPE_DEVICE_PING))
            {
                bridgeSerial.addDevice(extended->orig_addr);
                if (bridgeEndpoint.process(message, ready && master.peerMac(0) != EmptyMac))
                    return;
            }
        }
        if (!ready)
            return;
        if (master.peerMac(0) == EmptyMac)
        {
            events.countDropped();
            return;
        }
        master.enqueue(bytes, size);
    });
}

void TxEspNow::expireInput()
{
    if (input.active() != Input::EspNow)
        return;
    if (slave.connected(micros()) && uint32_t(millis() - lastWirelessFrame) < 1000)
        return;
    input.disconnected(Input::EspNow);
    slave.discardOutgoing();
#if defined(WMRXTX_ANALOG)
    if (WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Wireless)
    {
        WmTxEspNow::wirelessRcMicros.store(0);
        WmAnalogArming::wirelessState().observe(true, 0);
    }
#endif
#if !defined(WMRXTX_ANALOG)
    if (disconnectedCallback)
        disconnectedCallback();
#endif
}

void TxEspNow::tick()
{
    const uint32_t now = micros();
    if (!WmTxEspNow::bridgeMode())
    {
        slave.expire(now);
        expireInput();
#if defined(WMRXTX_ANALOG)
        if (WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Wireless &&
            !slave.connected(now))
        {
            WmTxEspNow::wirelessRcMicros.store(0);
            WmAnalogArming::wirelessState().observe(true, 0);
        }
#endif
        uint32_t dwell = EspNowChannelScan::DwellUs;
#if defined(WMRXTX_ANALOG)
        if (WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Waiting)
            // Leave time to visit all 13 channels inside the startup window.
            dwell = 200000;
#endif
        const uint8_t channel = channelScan.next(now, radio.firstChannel(), radio.lastChannel(),
                                                 slave.hasMaster(now), slave.sending(), dwell);
        if (channel && channel != radio.channel())
        {
            if (!radio.removePeer(Broadcast) || !radio.removePeer(knownPeer) || !radio.setChannel(channel))
            {
                stop();
                recovering = true;
                return;
            }
            knownPeer = {};
            resetLink(micros());
        }
    }
    else
    {
        master.expire(now);
        peerConnected.store(master.peerMac(0) != EmptyMac);
        if (master.peerMac(0) != EmptyMac)
            webserverPreventAutoStart = true;
    }

    const Mac peer = WmTxEspNow::bridgeMode() ? master.peerMac(0) : slave.masterMac();
    if (peer != knownPeer)
    {
        radio.removePeer(knownPeer);
        knownPeer = peer;
    }
    Packet packet;
    const bool send = WmTxEspNow::bridgeMode() ? master.tick(now, packet) : slave.tick(now, packet);
    if (send && !radio.send(packet))
    {
        if (WmTxEspNow::bridgeMode())
            master.sent(micros(), false);
        else
            slave.sent(micros(), false);
    }
}

void TxEspNow::reportErrors()
{
    const uint32_t errors = events.dropped() + (WmTxEspNow::bridgeMode() ? master.errors() : slave.errors());
    if (errors != reportedErrors && uint32_t(millis() - lastErrorReport) >= 1000)
    {
        ERRLN("TX ESP-NOW dropped/invalid/failed packets: %u", errors);
        reportedErrors = errors;
        lastErrorReport = millis();
    }
}

void TxEspNow::poll()
{
    if (connectionState > noCrossfire || InBindingMode)
    {
        stop();
        return;
    }
    if (WmTxEspNow::bridgeMode())
        readUsb();
#if defined(WMRXTX_ANALOG)
    WmTxEspNow::startup.expire(millis());
    const auto source = WmTxEspNow::startup.source.load();
    if (source == WmTxBridge::StartupSource::Wireless)
        WmTxBridge::expireWirelessRc(WmTxEspNow::wirelessRcMicros, micros());
    if (source == WmTxBridge::StartupSource::StoppingWifi)
    {
        stop();
        if (radio.powerOff())
            WmTxEspNow::startup.wifiStopped();
        return;
    }
    if (source == WmTxBridge::StartupSource::Analog)
        return;
#endif
    if (!firmwareOptions.hasUID)
    {
        stop();
        return;
    }
    if (ready && std::memcmp(uid.data(), firmwareOptions.uid, uid.size()))
    {
        stop();
        recovering = true;
    }
    if (!ready)
    {
        if (uint32_t(millis() - lastStart) >= 1000)
            start();
        return;
    }
    processEvents();
    const uint32_t now = micros();
    if (WmTxEspNow::bridgeMode() ? master.sendTimedOut(now) : slave.sendTimedOut(now))
    {
        ERRLN("TX ESP-NOW send completion timed out");
        stop();
        recovering = true;
        return;
    }
    tick();
    reportErrors();
}

bool initializeDevice()
{
    if (!WmTxEspNow::bridgeMode() && firmwareOptions.is_airport)
        return false;
    if (WmTxEspNow::bridgeMode())
    {
        bridgeEndpoint.begin(setWifiUpdateMode);
        crsfRouter.addConnector(&bridgeSerial);
    }
    else
    {
        bridge.addDevice(CRSF_ADDRESS_ELRS_LUA);
        bridge.addDevice(CRSF_ADDRESS_RADIO_TRANSMITTER);
        crsfRouter.addConnector(&bridge);
    }
    return true;
}

int startDevice()
{
#if defined(WMRXTX_ANALOG)
    if (WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Waiting)
        WmTxEspNow::startup.begin(true, millis());
#endif
    if (!firmwareOptions.hasUID)
        ERRLN("TX ESP-NOW requires a binding phrase");
    bridge.start();
    return DURATION_IMMEDIATELY;
}

int pollDevice()
{
    bridge.poll();
    return DURATION_IMMEDIATELY;
}
} // namespace

bool WmTxEspNow::selectRadioMode()
{
#if defined(RADIO_SX127X)
    const int irq = GPIO_PIN_DIO0;
    const int irq2 = GPIO_PIN_DIO0_2;
#else
    const int irq = GPIO_PIN_DIO1;
    const int irq2 = GPIO_PIN_DIO1_2;
#endif
#if defined(WMESPNOW_BRIDGE)
    constexpr bool bridgeEnabled = true;
#else
    constexpr bool bridgeEnabled = false;
#endif
    radioMode = WmTxBridge::classifyRadioMode(
        bridgeEnabled,
        {{GPIO_PIN_SCK, GPIO_PIN_MISO, GPIO_PIN_MOSI, GPIO_PIN_NSS, irq}},
        {{GPIO_PIN_NSS_2, irq2}},
        {GPIO_PIN_DIO0, GPIO_PIN_DIO0_2, GPIO_PIN_DIO1, GPIO_PIN_DIO1_2,
         GPIO_PIN_BUSY, GPIO_PIN_BUSY_2, GPIO_PIN_RST, GPIO_PIN_RST_2,
         GPIO_PIN_ANT_CTRL, hardware_pin(HARDWARE_ant_group), GPIO_PIN_PA_ENABLE, GPIO_PIN_RFamp_APC2,
         GPIO_PIN_RX_ENABLE, GPIO_PIN_TX_ENABLE, GPIO_PIN_RX_ENABLE_2, GPIO_PIN_TX_ENABLE_2});
    if (radioMode == RadioMode::Bridge)
        options_SetEspNowBridgeDeviceName();
#if defined(PLATFORM_ESP32) && defined(WMRXTX_ANALOG)
    if (radioMode == RadioMode::Transmitter)
        startup.begin(!firmwareOptions.is_airport, 0);
#endif
    return radioMode != RadioMode::Invalid;
}

bool WmTxEspNow::bridgeMode()
{
    return radioMode == RadioMode::Bridge;
}

bool WmTxEspNow::bridgeConnected()
{
    return bridge.bridgeConnected();
}

bool WmTxEspNow::radioEnabled()
{
    return radioMode == RadioMode::Transmitter;
}

bool WmTxEspNow::stopped()
{
    return bridge.stopped();
}

bool WmTxEspNow::serialSelected()
{
    return input.active() != Input::EspNow;
}

#if defined(WMRXTX_ANALOG)
bool WmTxEspNow::isWirelessConnector(const CRSFConnector *connector)
{
    return connector == &bridge;
}
#endif
void WmTxEspNow::serialReceived(const uint8_t frameType)
{
    bridge.serialReceived(frameType);
}

bool WmTxEspNow::serialDisconnected()
{
    input.disconnected(Input::Serial);
#if defined(WMRXTX_ANALOG)
    return true;
#else
    return input.active() == Input::EspNow;
#endif
}

void WmTxEspNow::setConnectionCallbacks(void (*connected)(), void (*disconnected)())
{
    connectedCallback = connected;
    disconnectedCallback = disconnected;
}

device_t TX_ESPNOW_device = {
    .initialize = initializeDevice,
    .start = startDevice,
    .event = nullptr,
    .timeout = pollDevice,
    .subscribe = EVENT_NONE,
};

namespace WmWeb
{
bool waitForEspNow()
{
    return !WmTxEspNow::stopped();
}

bool retryWifiEvent()
{
    return connectionState == wifiUpdate || connectionState > FAILURE_STATES;
}
}

#endif
