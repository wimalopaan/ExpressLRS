#include "WmI2cInputs.h"

#ifdef HAS_WM_I2C_INPUTS
#include <Wire.h>
#include "common.h"
#include "logging.h"
#include "options.h"
#include "WmI2cInputValues.h"
#include "WmI2cRead.h"
#include "WmAnalogArming.h"
#ifdef WM_I2C_DIAGNOSTICS
#include "WmI2cDiagnostics.h"
#endif
#ifdef WMESPNOW
#include "WmTxEspNow.h"
#endif
#ifdef WMI2C_PCAL8
#include "CRSFRouter.h"
#include "TXOTAConnector.h"
extern CRSFRouter crsfRouter;
extern TXOTAConnector otaConnector;
#endif

extern bool i2c_enabled;

namespace WmI2cInputs
{
namespace
{
constexpr uint32_t retryMs = 250;
constexpr uint8_t deviceCount = maxReportedDevices / 2;

bool due(uint32_t now, uint32_t time)
{
    return int32_t(now - time) >= 0;
}

bool writeRegister(uint8_t address, uint8_t reg, uint16_t value, bool word = false)
{
#ifdef WM_I2C_DIAGNOSTICS
    const uint32_t started = micros();
#endif
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (word)
        Wire.write(value >> 8);
    Wire.write(value & 0xff);
    const uint8_t txResult = Wire.endTransmission();
    const bool ok = txResult == 0;
#ifdef WM_I2C_DIAGNOSTICS
    WmI2cDiagnostics::recordI2c(micros() - started, ok, address, reg, 'W', txResult, -1, 0);
#endif
    return ok;
}

bool readRegister(uint8_t address, uint8_t reg, uint16_t &value, uint8_t bytes)
{
#ifdef WM_I2C_DIAGNOSTICS
    const uint32_t started = micros();
#endif
#if defined(WM_I2C_DIAGNOSTICS) && defined(WM_I2C_DIAGNOSTICS_STOP) && defined(WMI2C_PCAL8)
    const bool stopBeforeRead = stopForPcalRead(address, true);
#else
    const bool stopBeforeRead = false;
#endif
    const auto result = readRegisterValue(Wire, address, reg, bytes, stopBeforeRead, value);
#ifdef WM_I2C_DIAGNOSTICS
    WmI2cDiagnostics::recordI2c(micros() - started, result.ok, address, reg,
                                 stopBeforeRead ? 'S' : 'R', result.txResult, result.received, bytes);
#endif
    return result.ok;
}

bool enabled = false;
AddressScan addressScan;

bool localInputsActive()
{
#ifdef WMESPNOW
    const auto source = WmTxEspNow::startup.source.load();
    if (source != WmTxBridge::StartupSource::Analog && source != WmTxBridge::StartupSource::Wireless &&
        source != WmTxBridge::StartupSource::Unrestricted)
        return false;
#endif
    return connectionState < MODE_STATES && !InBindingMode;
}

#ifdef WMI2C_ADS1015
constexpr uint8_t adsAddress = 0x48;
struct AdsDevice
{
    Sample inputs[4];
    DeviceHealth health;
    uint32_t next = 0;
    uint8_t mask = 0;
    uint8_t input = 3;
    bool pending = false;

    void poll(uint8_t address, uint32_t now)
    {
        if (!mask || !due(now, next))
            return;
        if (pending)
        {
            uint16_t value;
            pending = false;
            if (!readRegister(address, 0x00, value, 2))
            {
                health.failed = true;
                next = millis() + retryMs;
                return;
            }
            const uint32_t readAt = millis();
            health.readOk(readAt);
            inputs[input].update(adsValue(value), readAt);
        }
        do {
            input = (input + 1) % 4;
        } while (!(mask & (1U << input)));
        // Single-shot, single-ended, +/-4.096 V, 3300 SPS, comparator disabled.
        pending = writeRegister(address, 0x01, 0xc3e3 | (input << 12), true);
        if (!pending)
            health.failed = true;
        next = millis() + (pending ? 2 : retryMs);
    }
};

struct AnalogSource
{
    const Sample *sample;
    uint16_t fallback;
};

AdsDevice ads[deviceCount];
AnalogSource analogSources[MAX_ADC_CHANNELS];
uint8_t analogSourcesCount = 0;

void loadAnalog()
{
    const int fields = hardware_int(HARDWARE_i2c_analog_count);
    const auto *entries = hardware_i16_array(HARDWARE_i2c_analog);
    const int available = MAX_ADC_CHANNELS - std::min(MAX_ADC_CHANNELS, GPIO_PIN_ADC_INPUTS_COUNT);
    if (fields % 3 || fields / 3 > available)
        ERRLN("WM I2C: i2c_analog requires address/input/fallback triples within the RC channel limit");
    for (int i = 0; i + 2 < fields && analogSourcesCount < available; i += 3)
    {
        const int address = entries[i], input = entries[i + 1], fallback = entries[i + 2];
        auto &source = analogSources[analogSourcesCount++];
        source.fallback = CRSF_CHANNEL_VALUE_MID;
        if (fallback >= CRSF_CHANNEL_VALUE_STD_MIN && fallback <= CRSF_CHANNEL_VALUE_STD_MAX)
            source.fallback = fallback;
        else
        {
            ERRLN("WM I2C: invalid ADS1015 fallback for entry %d", i / 3);
            continue;
        }
        if (address < adsAddress || address >= adsAddress + deviceCount || input < 0 || input >= 4)
        {
            ERRLN("WM I2C: invalid ADS1015 address/input for entry %d", i / 3);
            continue;
        }
        auto &dev = ads[address - adsAddress];
        dev.mask |= 1U << input;
        source.sample = &dev.inputs[input];
    }
    enabled |= analogSourcesCount != 0;
}
#endif

#ifdef WMI2C_PCAL8
constexpr uint8_t maxGroups = 16;
static_assert(CRSF_EXT_FRAME_SIZE(3 + 3 * maxGroups) + 2 <= CRSF_MAX_PACKET_LEN, "SET4M frame too large");
constexpr uint32_t switchSendIntervalMs = 50;
constexpr uint32_t switchRefreshMs = 1000;

struct PcalDevice
{
    SwitchInput inputs[8];
    DeviceHealth health;
    uint32_t next = 0;
    uint8_t address = 0;
    uint8_t mask = 0;
    uint8_t up = 0;
    enum Phase : uint8_t { Init, PullUp, ReadUp, ReadDown } phase = Init;

    void poll(uint32_t now)
    {
        if (!mask || !due(now, next))
            return;
        uint16_t value;
        switch (phase)
        {
        case Init:
            if (writeRegister(address, 0x03, 0xff) && writeRegister(address, 0x43, mask))
            {
                phase = PullUp;
                return;
            }
            break;
        case PullUp:
            if (writeRegister(address, 0x44, mask))
            {
                phase = ReadUp;
                next = millis() + 2;
                return;
            }
            break;
        case ReadUp:
            if (readRegister(address, 0x00, value, 1) && writeRegister(address, 0x44, 0))
            {
                up = value;
                phase = ReadDown;
                next = millis() + 2;
                return;
            }
            break;
        case ReadDown:
            if (readRegister(address, 0x00, value, 1))
            {
                health.readOk(millis());
                for (uint8_t i = 0; i < 8; ++i)
                    if (mask & (1U << i))
                        inputs[i].observe(up & (1U << i), value & (1U << i), now);
                phase = PullUp;
                next = millis() + 5;
                return;
            }
            break;
        }
        health.failed = true;
        for (auto &input : inputs)
            input.count = 0;
        phase = Init;
        next = millis() + retryMs;
    }
};

struct SwitchSource
{
    const SwitchInput *input;
    uint8_t group;
    uint8_t shift;
    uint8_t fallback;
    uint8_t pin;
    uint8_t mode;
};
struct GroupMapping
{
    uint8_t address;
    uint16_t occupied;
};
PcalDevice pcal[deviceCount];
SwitchSource switchSources[deviceCount * 8];
GroupMapping groups[maxGroups];
uint8_t switchSourceCount = 0;
uint8_t groupCount = 0;
WmMultiSwitchMerge switchMerge;
#if defined(PLATFORM_ESP32)
portMUX_TYPE switchMergeLock = portMUX_INITIALIZER_UNLOCKED;
#endif

void lockSwitchMerge()
{
#if defined(PLATFORM_ESP32)
    portENTER_CRITICAL(&switchMergeLock);
#endif
}

void unlockSwitchMerge()
{
#if defined(PLATFORM_ESP32)
    portEXIT_CRITICAL(&switchMergeLock);
#endif
}

void loadSwitches()
{
    const int fields = hardware_int(HARDWARE_i2c_switch_count);
    const auto *entries = hardware_i16_array(HARDWARE_i2c_switch);
    if (fields % 5 || fields / 5 > int(sizeof(switchSources) / sizeof(switchSources[0])))
        ERRLN("WM I2C: i2c_switch requires up to 32 address/input/group/slot/fallback tuples");
    for (int i = 0; i + 4 < fields && switchSourceCount < sizeof(switchSources) / sizeof(switchSources[0]); i += 5)
    {
        const int address = entries[i], input = entries[i + 1], groupAddress = entries[i + 2],
            slot = entries[i + 3];
        int16_t fallback, mode;
        if (!isPcal8Address(address) || input < 0 || input >= 8 ||
            groupAddress < 0 || groupAddress > 255 ||
            !WmInputConfig::decodeSwitchFallback(entries[i + 4], fallback, mode) ||
            !WmInputConfig::switchSlotMask(slot, mode))
        {
            ERRLN("WM I2C: invalid PCAL entry %d", i / 5);
            continue;
        }
        uint8_t chip = 0;
        while (chip < deviceCount && pcal[chip].address && pcal[chip].address != address)
            ++chip;
        if (chip == deviceCount)
        {
            ERRLN("WM I2C: too many PCAL devices in entry %d", i / 5);
            continue;
        }
        uint8_t g = 0;
        while (g < groupCount && groups[g].address != groupAddress)
            ++g;
        const uint16_t slotMask = WmInputConfig::switchSlotMask(slot, mode);
        if (g == maxGroups || (groups[g].occupied & slotMask))
        {
            ERRLN("WM I2C: duplicate MultiSwitch slot or too many groups in entry %d", i / 5);
            continue;
        }
        if (g == groupCount)
        {
            groups[g].address = groupAddress;
            ++groupCount;
        }
        groups[g].occupied |= slotMask;
        auto &dev = pcal[chip];
        dev.address = address;
        dev.mask |= 1U << input;
        switchSources[switchSourceCount++] = {&dev.inputs[input], g, uint8_t(2 * slot),
                                              uint8_t(fallback), uint8_t(input), uint8_t(mode)};
    }
    for (uint8_t i = 0; i < groupCount; ++i)
        switchMerge.configure(groups[i].address, groups[i].occupied);
    uint16_t fallbacks[maxGroups]{};
    for (uint8_t i = 0; i < switchSourceCount; ++i)
    {
        const auto &source = switchSources[i];
        fallbacks[source.group] |= switchOutputValue(source.fallback, source.mode) << source.shift;
    }
    for (uint8_t i = 0; i < groupCount; ++i)
        switchMerge.updateLocal(groups[i].address, fallbacks[i]);
    enabled |= switchSourceCount != 0;
}

void sendSwitches(uint32_t now)
{
    static uint32_t lastSend = 0;
    static bool sent = false;
    static uint16_t previous[maxGroups];
    if (connectionState != connected || !groupCount)
    {
        sent = false;
        return;
    }
    if (sent && now - lastSend < switchSendIntervalMs)
        return;
    SwitchGroup snapshot[maxGroups];
    for (uint8_t i = 0; i < groupCount; ++i)
        snapshot[i] = {groups[i].address, 0};
    for (uint8_t i = 0; i < switchSourceCount; ++i)
    {
        const auto &source = switchSources[i];
        const auto &sample = source.input->sample;
        snapshot[source.group].word |= switchOutputValue(switchValue(sample, source.fallback, now),
                                                         source.mode) << source.shift;
    }
    const bool remoteValid = WmAnalogArming::hasFreshRemote(now);
    const uint32_t remoteGeneration = WmAnalogArming::remoteGeneration();
    lockSwitchMerge();
    switchMerge.syncRemote(remoteValid, remoteGeneration);
    for (uint8_t i = 0; i < groupCount; ++i)
    {
        switchMerge.updateLocal(snapshot[i].address, snapshot[i].word);
        switchMerge.combined(snapshot[i].address, snapshot[i].word);
    }
    unlockSwitchMerge();
    bool changed = !sent || now - lastSend >= switchRefreshMs;
    for (uint8_t i = 0; i < groupCount; ++i)
        changed |= previous[i] != snapshot[i].word;
    if (!changed)
        return;

    uint8_t bytes[CRSF_MAX_PACKET_LEN];
    encodeSwitchFrame(crsfRouter, bytes, snapshot, groupCount);
    otaConnector.forwardLocalSwitchMessage(reinterpret_cast<const crsf_header_t *>(bytes));
    for (uint8_t i = 0; i < groupCount; ++i)
        previous[i] = snapshot[i].word;
    sent = true;
    lastSend = now;
}
#endif

bool initialize()
{
    if (firmwareOptions.is_airport)
        return false;
#ifdef WMI2C_ADS1015
    loadAnalog();
#endif
#ifdef WMI2C_PCAL8
    loadSwitches();
#endif
    if (enabled && !i2c_enabled)
        ERRLN("WM I2C: inputs configured without an I2C bus");
    if (enabled && i2c_enabled)
    {
#if defined(PLATFORM_ESP32)
        Wire.setTimeOut(3);
#else
        Wire.setClockStretchLimit(1000);
#endif
    }
    return true;
}

int start()
{
    return DURATION_IMMEDIATELY;
}

int poll()
{
    if (addressScan.status().state == ScanState::Running)
    {
        addressScan.poll(Wire, i2c_enabled, localInputsActive(), WmAnalogArming::activeArmed(millis()));
        return 1;
    }
    if (!enabled)
        return 20;
    if (!localInputsActive())
        return 20;
    const uint32_t now = millis();
    if (i2c_enabled)
    {
#ifdef WMI2C_ADS1015
        for (uint8_t i = 0; i < deviceCount; ++i)
            ads[i].poll(adsAddress + i, now);
#endif
#ifdef WMI2C_PCAL8
        for (auto &dev : pcal)
            dev.poll(now);
#endif
    }
#ifdef WMI2C_PCAL8
    sendSwitches(millis());
#endif
    return 1;
}

bool reportDevice(uint8_t mask, const DeviceHealth &health, DeviceType type, uint8_t address,
                  uint8_t &index, uint32_t now, DeviceStatus &status)
{
    if (!mask || index-- != 0)
        return false;
    const auto state = !localInputsActive() ? DeviceState::Inactive :
        !i2c_enabled ? DeviceState::NoBus : health.state(now);
    status = {type, address, state};
    return true;
}
}

bool deviceStatus(uint8_t index, DeviceStatus &status)
{
    const uint32_t now = millis();
#ifdef WMI2C_ADS1015
    for (uint8_t i = 0; i < deviceCount; ++i)
        if (reportDevice(ads[i].mask, ads[i].health, DeviceType::Ads1015, adsAddress + i, index, now, status))
            return true;
#endif
#ifdef WMI2C_PCAL8
    for (const auto &dev : pcal)
        if (reportDevice(dev.mask, dev.health, DeviceType::Pcal8, dev.address, index, now, status))
        {
            for (uint8_t i = 0; i < switchSourceCount; ++i)
            {
                const auto &source = switchSources[i];
                if (source.input == &dev.inputs[source.pin])
                    recordSwitchStatus(status, source.pin, source.input->sample, source.fallback, now);
            }
            return true;
        }
#endif
    return false;
}

void startScan()
{
    addressScan.start(i2c_enabled, !firmwareOptions.is_airport && localInputsActive(),
                      WmAnalogArming::activeArmed(millis()));
}

void cancelScan()
{
    addressScan.cancel();
}

ScanStatus scanStatus()
{
    return addressScan.status();
}

#ifdef WMI2C_PCAL8
WmMultiSwitchMerge::Result mergeRemoteSwitchFrame(const uint8_t *input, size_t inputLength,
                                                   uint8_t *output, size_t capacity,
                                                   size_t &outputLength, bool remoteValid)
{
    if (!localInputsActive())
        return WmMultiSwitchMerge::Result::PassThrough;
    const uint32_t generation = WmAnalogArming::remoteGeneration();
    lockSwitchMerge();
    switchMerge.syncRemote(remoteValid, generation);
    const auto result = switchMerge.transform(input, inputLength, output, capacity, outputLength, remoteValid);
    unlockSwitchMerge();
    return result;
}
#endif

#ifdef WMI2C_ADS1015
uint8_t analogCount()
{
    return analogSourcesCount;
}

bool readAnalog(uint8_t index, uint16_t &value)
{
    const auto *sample = analogSources[index].sample;
    if (!sample || !sample->fresh(millis()))
        return false;
    value = sample->value;
    return true;
}

uint16_t analogFallback(uint8_t index)
{
    return analogSources[index].fallback;
}
#endif
}

device_t WmI2cInputs_device = {
    .initialize = WmI2cInputs::initialize,
    .start = WmI2cInputs::start,
    .event = nullptr,
    .timeout = WmI2cInputs::poll,
    .subscribe = EVENT_NONE,
};
#endif
