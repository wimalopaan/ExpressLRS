#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(TARGET_RX) && defined(PLATFORM_ESP32)
#include "WmMultiSwitchDevice.h"
#include "CRSFRouter.h"
#include "FIFO.h"
#include "config.h"
#include "logging.h"
#include "RxRadioMode.h"
#include "devButton.h"
#include "devServoOutput.h"
#if defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
#include "rx_espnow.h"
#endif
#include <Arduino.h>
#include <driver/gpio.h>

namespace WmMultiSwitch
{
namespace
{
constexpr unsigned StorageOffset = 512;
constexpr uint32_t StorageMagic = 0x574d5301;
struct Record
{
    uint32_t magic;
    Settings settings;
    uint32_t checksum;
};
static_assert(sizeof(rx_config_t) <= StorageOffset, "Multiswitch config overlaps RxConfig");
constexpr unsigned TransportOffset = RESERVED_EEPROM_SIZE - 1;
constexpr uint8_t TransportUart = 0x75;
static_assert(StorageOffset + sizeof(Record) <= TransportOffset, "Multiswitch config exceeds EEPROM");

uint32_t checksum(const Settings &value)
{
    uint32_t hash = 2166136261U;
    const auto *bytes = reinterpret_cast<const uint8_t *>(&value);
    for (unsigned i = 0; i < sizeof(value); ++i) hash = (hash ^ bytes[i]) * 16777619U;
    return hash;
}

Settings settings, applied;
uint32_t revision = 1, appliedRevision, savedRevision;
uint32_t editedAt;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Engine engine;
UartLink uartLink;
FIFO<256> input;
bool commandsEnabled;
constexpr uint8_t TestCommand = 0xff;
constexpr auto StatusFrame = static_cast<crsf_frame_type_e>(0x7f);
}

void load(ELRS_EEPROM &storage)
{
    Record record{};
    storage.Get(StorageOffset, record);
    if (record.magic == StorageMagic && record.checksum == checksum(record.settings))
        settings = record.settings;
    else
    {
        if (record.magic == StorageMagic) ERRLN("Invalid multiswitch settings checksum");
        settings = Settings{};
    }
    savedRevision = ++revision;
}

void save(ELRS_EEPROM &storage)
{
    const auto now = millis();
    portENTER_CRITICAL(&mux);
    const auto current = revision;
    if (current == savedRevision || now - editedAt < 1000)
    {
        portEXIT_CRITICAL(&mux);
        return;
    }
    const auto value = settings;
    portEXIT_CRITICAL(&mux);
    Record record{StorageMagic, value, checksum(value)};
    storage.Put(StorageOffset, record);
    storage.Commit();
    portENTER_CRITICAL(&mux);
    if (revision == current) savedRevision = current;
    portEXIT_CRITICAL(&mux);
}

void resetStorage(ELRS_EEPROM &storage)
{
    // The receiver commits its factory defaults immediately after this.
    storage.WriteByte(StorageOffset, 0);
    storage.WriteByte(TransportOffset, 0);
    portENTER_CRITICAL(&mux);
    settings = Settings{};
    savedRevision = ++revision;
    portEXIT_CRITICAL(&mux);
}

Settings getSettings()
{
    portENTER_CRITICAL(&mux);
    const auto value = settings;
    portEXIT_CRITICAL(&mux);
    return value;
}

void setSettings(const Settings &value)
{
    const auto now = millis();
    portENTER_CRITICAL(&mux);
    settings = value;
    editedAt = now;
    ++revision;
    portEXIT_CRITICAL(&mux);
}

void enableCommands() { commandsEnabled = true; }

#if defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
void selectTransport(ELRS_EEPROM &storage)
{
    if (!isEspNowSlaveMode()) return;
    const int rx = GPIO_PIN_RCSIGNAL_RX;
    const int tx = GPIO_PIN_RCSIGNAL_TX;
    const int button = GPIO_PIN_BUTTON;
    const int led = GPIO_PIN_LED_RED;
    if (rx < 0 || tx < 0 || !GPIO_IS_VALID_GPIO(rx) || !GPIO_IS_VALID_OUTPUT_GPIO(tx) || rx == tx ||
        rx == button || tx == button || rx == led || tx == led ||
        OPT_CRSF_RCVR_NO_SERIAL || firmwareOptions.is_airport || !firmwareOptions.uart_baud)
    {
        if (storage.ReadByte(TransportOffset) == TransportUart)
            ERRLN("Multiswitch UART unavailable; falling back to ESP-NOW");
        return;
    }

    bool uart = storage.ReadByte(TransportOffset) == TransportUart;
    if (button >= 0 && GPIO_IS_VALID_GPIO(button))
    {
        pinMode(button, INPUT_PULLUP);
        const bool signal = led >= 0 && GPIO_IS_VALID_OUTPUT_GPIO(led) && led != button;
        servoIdleMultiswitchPins(signal ? led : UNDEF_PIN);
        if (signal) pinMode(led, OUTPUT);
        const auto start = millis();
        BootTransportButton selection(start, digitalRead(button) == LOW);
        while (millis() - start < 2000U)
        {
            const auto now = millis();
            if (signal) digitalWrite(led, ((now - start) / 100U % 2U == 0) != GPIO_LED_RED_INVERTED);
            if (selection.pressedAndReleased(now, digitalRead(button) == LOW))
            {
                uart = !uart;
                storage.WriteByte(TransportOffset, uart ? TransportUart : 0);
                storage.Commit();
                break;
            }
            delay(5);
        }
        if (signal) digitalWrite(led, GPIO_LED_RED_INVERTED);
        if (digitalRead(button) == LOW) buttonIgnoreUntilRelease();
    }
    if (uart) rxRadioMode = RxRadioMode::MultiswitchUart;
}
#endif

static void enqueue(uint8_t kind, const uint8_t *payload, uint8_t size)
{
    input.lock();
    const bool fits = input.free() >= size + 2U;
    if (fits)
    {
        input.push(size);
        input.push(kind);
        input.pushBytes(payload, size);
    }
    input.unlock();
    if (!fits) ERRLN("Multiswitch command queue full");
}

void test(uint8_t index, uint8_t action)
{
    if (!commandsEnabled) return;
    const uint8_t payload[] = {index, action};
    enqueue(TestCommand, payload, sizeof(payload));
}

bool isModuleFrame(const crsf_header_t *message)
{
    if (message->type != CRSF_FRAMETYPE_COMMAND || message->frame_size < 7) return false;
    const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
    if (ext->dest_addr != CRSF_ADDRESS_BROADCAST || ext->payload[0] != CRSF_COMMAND_SWITCH) return false;
    switch (ext->payload[1])
    {
    case Engine::Start:
        return message->frame_size == 8 && ext->payload[3] >= 4 && ext->payload[3] < 8;
    case Engine::Stop:
        return message->frame_size == 7 && ext->payload[2] != 0;
    case Engine::Mirror:
        return message->frame_size == 8;
    default:
        return false;
    }
}

void receive(const crsf_header_t *message)
{
    if (!commandsEnabled || message->type != CRSF_FRAMETYPE_COMMAND || message->frame_size < 6 ||
        message->frame_size > CRSF_MAX_PACKET_LEN - 2) return;
    const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
    if (ext->payload[0] != CRSF_COMMAND_SWITCH) return;
    const bool broadcast = ext->dest_addr == CRSF_ADDRESS_BROADCAST;
    if (broadcast ? !isModuleFrame(message) : ext->orig_addr != CRSF_ADDRESS_RADIO_TRANSMITTER) return;
    if (!broadcast && ext->payload[1] != Engine::Set && ext->payload[1] != Engine::Set4 &&
        ext->payload[1] != Engine::Set4M && ext->payload[1] != Engine::Prop) return;
    enqueue(broadcast, ext->payload + 1, message->frame_size - 5);
}

bool acceptsRouterInput(const CRSFConnector *connector)
{
#if defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
    if (isEspNowSlaveMode()) return connector == &espNow;
#endif
    return !isMultiswitchUartMode();
}

void receiveUart(const crsf_header_t *message)
{
    if (connectionState >= MODE_STATES) return;
    const auto now = millis();
    if (isUartRcFrame(message))
        uartLink.refresh(now);
    else if (commandsEnabled && message->type == CRSF_FRAMETYPE_COMMAND && isUartSwitchCommand(getSettings(), message))
    {
        uartLink.refresh(now);
        receive(message);
    }
    else if (isModuleFrame(message) && uartLink.active(now))
        receive(message);
}

bool uartConnected(uint32_t now)
{
    return uartLink.active(now);
}

void update(uint32_t now, bool connected, uint8_t enabled, int statusPin)
{
    static uint32_t lastStatus;
    static bool wasConnected;
    static bool testing;
    portENTER_CRITICAL(&mux);
    const bool changed = appliedRevision != revision;
    if (changed)
    {
        applied = settings;
        appliedRevision = revision;
    }
    portEXIT_CRITICAL(&mux);
    if (changed)
    {
        engine.configure(applied);
        testing = false;
    }
    if (!connected || (!enabled && statusPin < 0))
    {
        input.lock();
        input.flush();
        input.unlock();
        engine.tick(now, false, enabled);
        testing = wasConnected = false;
        return;
    }
    if (!wasConnected || changed) engine.tick(now, true, enabled);
    for (unsigned i = 0; i < 16; ++i)
    {
        uint8_t payload[CRSF_MAX_PACKET_LEN];
        input.lock();
        if (!input.size())
        {
            input.unlock();
            break;
        }
        const uint8_t length = input.pop();
        const uint8_t kind = input.pop();
        input.popBytes(payload, length);
        input.unlock();
        if (kind == TestCommand)
        {
            if (payload[1] == 0)
            {
                if (testing) engine.configure(applied);
                testing = false;
                engine.tick(now, true, enabled);
            }
            else if (payload[0] >= Outputs || (enabled & (1U << payload[0])))
            {
                if (!testing) engine.configure(applied);
                testing = true;
                engine.test(payload[0], payload[1] == 2, now);
            }
        }
        else if (!testing)
            engine.command(payload, length, kind, now);
    }
    engine.tick(now, true, enabled);
    Packet packet;
    while (engine.pop(packet))
    {
        if (testing) continue;
        uint8_t bytes[] = {0, 0, 0, 0, 0, CRSF_COMMAND_SWITCH, packet.command, packet.address, packet.value, 0};
        auto *frame = reinterpret_cast<crsf_ext_header_t *>(bytes);
        const uint8_t size = packet.command == Engine::Stop ? 7 : 8;
        crsfRouter.SetExtendedHeaderAndCrc(frame, CRSF_FRAMETYPE_COMMAND, size, CRSF_ADDRESS_BROADCAST, CRSF_ADDRESS_CRSF_RECEIVER);
        crsfRouter.deliverMessageTo(CRSF_ADDRESS_BROADCAST, reinterpret_cast<crsf_header_t *>(frame));
    }
    if (applied.status && statusPin >= 0 && (!wasConnected || now - lastStatus >= 500))
    {
        lastStatus = now;
        uint8_t bytes[] = {0, 0, 0, 0, 0, CRSF_COMMAND_SWITCH, 6100 >> 8, 6100 & 0xff,
            applied.physical, uint8_t(digitalRead(statusPin) == LOW), 0};
        auto *frame = reinterpret_cast<crsf_ext_header_t *>(bytes);
        crsfRouter.SetExtendedHeaderAndCrc(frame, StatusFrame, 9, CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_ADDRESS_CRSF_RECEIVER);
        crsfRouter.deliverMessage(nullptr, reinterpret_cast<crsf_header_t *>(frame));
    }
    wasConnected = true;
}

const std::array<uint8_t, Outputs> &duties() { return engine.duties(); }
bool usesPwm(unsigned index) { return applied.output[index].pwm != 0; }
}
#endif
