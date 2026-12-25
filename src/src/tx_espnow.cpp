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
#include "WmTxInputArbiter.h"
#include "WmTxRadioMode.h"
#include "common.h"
#include "logging.h"
#include "options.h"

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

namespace
{
using namespace EspNowProtocol;
using WmTxBridge::Input;
using WmTxBridge::RadioMode;

RadioMode radioMode = RadioMode::Invalid;
WmTxBridge::InputArbiter input;
void (*connectedCallback)() = nullptr;
void (*disconnectedCallback)() = nullptr;

class TxEspNow final : public CRSFConnector
{
public:
    void start();
    void poll();
    void receive(const uint8_t *source, const uint8_t *data, size_t size);
    void sent(bool success);
    void serialReceived(uint8_t frameType);
    bool stopped() const { return radioStopped.load(); }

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
    if (ready.load())
    {
        ready = false;
        radio.stop();
    }
    radioStopped = true;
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
    if (frame.data[2] < CRSF_FRAMETYPE_DEVICE_PING)
        return;
#endif
    const uint32_t now = millis();
    if (!input.accept(Input::EspNow, now))
        return;
    lastWirelessFrame = now;
    webserverPreventAutoStart = true;
#if !defined(WMRXTX_ANALOG)
    if (connectionState == noCrossfire && connectedCallback)
        connectedCallback();
#endif
    crsfRouter.processMessage(this, reinterpret_cast<crsf_header_t *>(frame.data.data()));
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
        const uint8_t channel = channelScan.next(now, radio.firstChannel(), radio.lastChannel(),
                                                 slave.hasMaster(now), slave.sending());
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
    if (connectionState > noCrossfire || InBindingMode || !firmwareOptions.hasUID)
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
    if (WmTxEspNow::bridgeMode())
        readUsb();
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
    if (!WmTxEspNow::bridgeMode())
    {
        bridge.addDevice(CRSF_ADDRESS_ELRS_LUA);
        bridge.addDevice(CRSF_ADDRESS_RADIO_TRANSMITTER);
        crsfRouter.addConnector(&bridge);
    }
    return true;
}

int startDevice()
{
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
#if defined(PLATFORM_ESP32) && defined(WMRXTX_ANALOG)
    if (radioMode == RadioMode::Transmitter)
    {
        const int vbatChannel = digitalPinToAnalogChannel(hardware_pin(HARDWARE_vbat));
        if (vbatChannel >= SOC_ADC_MAX_CHANNEL_NUM)
            radioMode = RadioMode::Invalid;
        const int count = std::min(int(MAX_ADC_CHANNELS), int(GPIO_PIN_ADC_INPUTS_COUNT));
        for (int i = 0; i < count; ++i)
        {
            const int channel = digitalPinToAnalogChannel(GPIO_PIN_ADC_INPUTS[i]);
            if (channel >= SOC_ADC_MAX_CHANNEL_NUM)
                radioMode = RadioMode::Invalid;
        }
    }
#endif
    return radioMode != RadioMode::Invalid;
}

bool WmTxEspNow::bridgeMode()
{
    return radioMode == RadioMode::Bridge;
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
