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
#include "config.h"
#include "devWIFI.h"
#include "logging.h"
#include "options.h"
#if defined(WMRXTX_ANALOG)
#include "WmAnalogArming.h"
#endif

#ifndef WMTX_ESPNOW_CHANNEL
#define WMTX_ESPNOW_CHANNEL 1
#endif
static_assert(WMTX_ESPNOW_CHANNEL >= 1 && WMTX_ESPNOW_CHANNEL <= 13, "Invalid TX ESP-NOW channel");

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
uint8_t bridgeTxPower = WmTxBridgeSettings::DefaultTxDbm;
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
        const uint32_t generation = routeGeneration.load();
        if (!ready || WmTxEspNow::bridgeMode() || input.active() != Input::EspNow)
            return;
        const auto *data = reinterpret_cast<const uint8_t *>(message);
        const size_t size = size_t(message->frame_size) + 2;
        if (!validFrame(data, size))
        {
            ERRLN("TX ESP-NOW invalid outgoing frame");
            return;
        }
        events.pushControlFrame(generation, data, size);
    }

private:
    EspNowMasterLink master;
    EspNowSlaveLink control{Role::Control};
    std::array<bool, 2> usbRcCached{};
    std::array<uint32_t, 2> lastUsbRc{};
    bool rxSessionKnown = false;
    uint32_t rxSession = 0;
    Mac rxSessionPeer{};
    Frame pendingModel;
    bool pendingModelValid = false;
    void invalidateRxControl();
    void expireUsbRc(uint32_t now);
    void updateTxSession();
    void advanceRouteGeneration()
    {
        // The device loop is the only writer; readers may run in another context.
        routeGeneration.store(routeGeneration.load() + 1);
    }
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
    std::atomic<uint32_t> routeGeneration{0};
    uint32_t txSessionGeneration = 0;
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
    if (!WmTxEspNow::bridgeMode())
    {
        master.reset(uid, mac, session, now);
        master.setControlOnly(true);
        master.setControlAllowed(true);
        updateTxSession();
    }
    else
    {
        if (peerConnected.load())
            pendingModelValid = false;
        peerConnected.store(false);
        invalidateRxControl();
        rxSessionKnown = false;
        control.reset(uid, mac, session, now);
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
    const uint8_t txPower = WmTxEspNow::bridgeMode() ? bridgeTxPower : WmTxBridgeSettings::DefaultTxDbm;
    if (!radio.start(mac, onReceive, onSent, WMTX_ESPNOW_CHANNEL, txPower,
                     WmTxEspNow::bridgeMode()))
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
    if (WmTxEspNow::bridgeMode())
    {
        if (peerConnected.load())
            pendingModelValid = false;
        invalidateRxControl();
        rxSessionKnown = false;
        if (ready.load())
            usbParser.Reset();
    }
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

void TxEspNow::invalidateRxControl()
{
    control.discardControlChannels();
    control.discardOutgoing();
    usbRcCached = {};
}

void TxEspNow::expireUsbRc(const uint32_t now)
{
    static constexpr uint8_t rcTypes[] = {
        CRSF_FRAMETYPE_RC_CHANNELS_PACKED,
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
        CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED,
#endif
    };
    for (size_t i = 0; i < sizeof(rcTypes) / sizeof(rcTypes[0]); ++i)
    {
        if (usbRcCached[i] && uint32_t(now - lastUsbRc[i]) >= 100000)
        {
            if (!control.discardControlChannels(rcTypes[i]))
                ERRLN("RX ESP-NOW bridge could not invalidate USB RC type 0x%02x", rcTypes[i]);
            usbRcCached[i] = false;
            ERRLN("RX ESP-NOW bridge USB RC type 0x%02x timed out", rcTypes[i]);
        }
    }
}

void TxEspNow::updateTxSession()
{
    const uint32_t generation = master.controlGeneration();
    if (txSessionGeneration == generation)
        return;
    txSessionGeneration = generation;
    advanceRouteGeneration();
    master.discardOutgoing();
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
    {
        advanceRouteGeneration();
        master.discardOutgoing();
    }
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
        if (!baseChannels || master.controlSlot() == NoSlot ||
            !WmTxEspNow::startup.acceptWireless(millis()))
            return;
    }
    else if (source != WmTxBridge::StartupSource::Unrestricted &&
             source != WmTxBridge::StartupSource::Wireless)
        return;
    if (source == WmTxBridge::StartupSource::Wireless && master.controlSlot() == NoSlot)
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
            if (!WmTxEspNow::bridgeMode())
            {
                master.receive(event.source, event.data.data(), event.size, event.time);
                updateTxSession();
            }
            else
            {
                if (int32_t(event.time - channelStarted) < 0)
                    continue;
                expireUsbRc(micros());
                const bool wasConnected = control.connected(event.time);
                PacketView packet;
                const bool decoded = decodePacket(event.source, Span<const uint8_t>{event.data.data(), event.size},
                                                  uid, mac, packet);
                if (control.receive(event.source, event.data.data(), event.size, event.time) && decoded)
                {
                    const bool changedSession = rxSessionKnown &&
                        (rxSessionPeer != event.source || rxSession != packet.session);
                    if (peerConnected.load() && (!wasConnected || changedSession))
                    {
                        pendingModelValid = false;
                        peerConnected.store(false);
                    }
                    if (!rxSessionKnown || changedSession || !wasConnected)
                        invalidateRxControl();
                    rxSessionKnown = true;
                    rxSessionPeer = event.source;
                    rxSession = packet.session;
                }
            }
        }
        else if (event.type == EspNowEvents::Type::Sent)
        {
            if (!WmTxEspNow::bridgeMode())
                master.sent(event.time, event.success);
            else
            {
                expireUsbRc(micros());
                control.sent(event.time, event.success);
            }
        }
        else if (event.type == EspNowEvents::Type::ControlFrame && !WmTxEspNow::bridgeMode() &&
                 input.active() == Input::EspNow && event.time == routeGeneration.load() &&
                 master.controlSlot() != NoSlot)
        {
            if (!master.enqueueForControl(event.data.data(), event.size))
                ERRLN("TX ESP-NOW frame could not be queued for control");
        }
        else if (event.type == EspNowEvents::Type::ControlFrame)
            ERRLN("TX ESP-NOW discarded frame from an expired control route");

        Frame frame;
        while (WmTxEspNow::bridgeMode() ? control.popFrame(frame) : master.popFrame(frame))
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
        if (!validFrame(bytes, size))
        {
            ERRLN("ESP-NOW bridge invalid USB frame");
            return;
        }
        if (message->type >= CRSF_FRAMETYPE_DEVICE_PING &&
            message->frame_size >= CRSF_EXT_FRAME_SIZE(0))
        {
            const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
            if (extended->dest_addr == CRSF_ADDRESS_ESPNOW_BRIDGE ||
                (extended->dest_addr == CRSF_ADDRESS_BROADCAST &&
                 message->type == CRSF_FRAMETYPE_DEVICE_PING))
            {
                bridgeSerial.addDevice(extended->orig_addr);
                if (bridgeEndpoint.process(message, ready && control.connected(micros())))
                    return;
            }
        }
        const uint32_t now = micros();
        expireUsbRc(now);
        if (message->type == CRSF_FRAMETYPE_COMMAND)
        {
            if (message->frame_size < CRSF_EXT_FRAME_SIZE(2))
            {
                ERRLN("ESP-NOW bridge command too short");
                return;
            }
            const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
            if (extended->payload[0] == CRSF_COMMAND_SUBCMD_RX &&
                extended->payload[1] == CRSF_COMMAND_MODEL_SELECT_ID)
            {
                if (message->frame_size < CRSF_EXT_FRAME_SIZE(3))
                {
                    ERRLN("ESP-NOW bridge model selection missing ID");
                    return;
                }
                if (!ready || !control.connected(now))
                {
                    pendingModel = Frame{Span<const uint8_t>{bytes, size}};
                    pendingModelValid = true;
                }
                else if (!control.enqueue(bytes, size))
                    ERRLN("ESP-NOW bridge model selection enqueue failed");
                return;
            }
        }
        if (!ready || !control.connected(now))
        {
            ERRLN("ESP-NOW bridge USB frame dropped: master not connected");
            return;
        }
        if (!control.enqueue(bytes, size))
        {
            ERRLN("ESP-NOW bridge USB frame enqueue failed");
            return;
        }
        if (isControlRcFrame(message->type))
        {
            const size_t index = message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED ? 0 : 1;
            usbRcCached[index] = true;
            lastUsbRc[index] = now;
        }
    });
}

void TxEspNow::expireInput()
{
    if (input.active() != Input::EspNow)
        return;
    if (master.controlSlot() != NoSlot && uint32_t(millis() - lastWirelessFrame) < 1000)
        return;
    input.disconnected(Input::EspNow);
    advanceRouteGeneration();
    master.discardOutgoing();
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
    if (WmTxEspNow::bridgeMode())
    {
        control.expire(now);
        expireUsbRc(now);
        const bool connected = control.connected(now);
        const bool wasConnected = peerConnected.load();
        if (!connected && wasConnected)
        {
            pendingModelValid = false;
            invalidateRxControl();
        }
        if (connected && !wasConnected)
            DBGLN("ESP-NOW bridge connected; PC must supply RX model ID if required");
        peerConnected.store(connected);
        if (connected)
        {
            webserverPreventAutoStart = true;
            if (pendingModelValid)
            {
                if (control.enqueue(pendingModel.data.data(), pendingModel.size))
                    pendingModelValid = false;
                else
                    ERRLN("ESP-NOW bridge pending model selection enqueue failed");
            }
        }
        // Also leave time to discover an analog TX during its three-second startup window.
        const uint8_t channel = channelScan.next(now, radio.firstChannel(), radio.lastChannel(),
                                                 connected, control.sending(), 200000);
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
        updateTxSession();
        expireInput();
#if defined(WMRXTX_ANALOG)
        if (WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Wireless &&
            master.controlSlot() == NoSlot)
        {
            WmTxEspNow::wirelessRcMicros.store(0);
            WmAnalogArming::wirelessState().observe(true, 0);
        }
#endif
        peerConnected.store(master.controlSlot() != NoSlot);
        if (master.controlSlot() != NoSlot)
            webserverPreventAutoStart = true;
    }

    const Mac peer = WmTxEspNow::bridgeMode() ? control.masterMac() : master.peerMac(ControlSlot);
    if (peer != knownPeer)
    {
        radio.removePeer(knownPeer);
        knownPeer = peer;
    }
    Packet packet;
    const bool send = WmTxEspNow::bridgeMode() ? control.tick(now, packet) : master.tick(now, packet);
    if (send && !radio.send(packet))
    {
        if (WmTxEspNow::bridgeMode())
            control.sent(micros(), false);
        else
            master.sent(micros(), false);
    }
}

void TxEspNow::reportErrors()
{
    const uint32_t errors = events.dropped() + (WmTxEspNow::bridgeMode() ? control.errors() : master.errors());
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
#if defined(WMRXTX_ANALOG)
    if (!WmTxEspNow::bridgeMode())
    {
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
    }
#endif
    if (!firmwareOptions.hasUID)
    {
        stop();
        if (WmTxEspNow::bridgeMode())
            readUsb();
        return;
    }
    if (ready && std::memcmp(uid.data(), firmwareOptions.uid, uid.size()))
    {
        stop();
        recovering = true;
    }
    if (!ready)
    {
        if (WmTxEspNow::bridgeMode())
            readUsb();
        if (uint32_t(millis() - lastStart) >= 1000)
            start();
        return;
    }
    if (WmTxEspNow::bridgeMode())
        expireUsbRc(micros());
    processEvents();
    const uint32_t now = micros();
    if (WmTxEspNow::bridgeMode() ? control.sendTimedOut(now) : master.sendTimedOut(now))
    {
        ERRLN("TX ESP-NOW send completion timed out");
        stop();
        recovering = true;
        return;
    }
    tick();
    if (WmTxEspNow::bridgeMode())
        readUsb();
    reportErrors();
}

bool initializeDevice()
{
    if (!WmTxEspNow::bridgeMode() && firmwareOptions.is_airport)
        return false;
    if (WmTxEspNow::bridgeMode())
    {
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
    if (WmTxEspNow::bridgeMode())
    {
        bridgeTxPower = config.GetBridgeEspNowPower();
        bridgeEndpoint.begin(setWifiUpdateMode, bridgeTxPower,
                             [](uint8_t power) { return config.SetBridgeEspNowPower(power); });
    }
#if defined(WMRXTX_ANALOG)
    if (!WmTxEspNow::bridgeMode() && WmTxEspNow::startup.source.load() == WmTxBridge::StartupSource::Waiting)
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
