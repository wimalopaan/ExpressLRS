#pragma once

#include <stdint.h>
#include "WmAnalogPinPolicy.h"

namespace WmInputConfig
{
constexpr uint8_t maxAnalogInputs = 16;
constexpr uint8_t maxSwitchInputs = 32;

struct AdsInput
{
    int16_t address;
    int16_t input;
    int16_t fallback;
};

struct SwitchInput
{
    int16_t address;
    int16_t input;
    int16_t group;
    int16_t slot;
    int16_t fallback;
    int16_t mode;
};

enum SwitchMode : int16_t { SingleOutput = 0, TwoOutputs = 1 };

// The mode uses bit 2 of the stored fallback so older firmware rejects split entries.
inline bool decodeSwitchFallback(int encoded, int16_t &fallback, int16_t &mode)
{
    if (encoded < 0 || encoded > 6 || (encoded & 3) > 2)
        return false;
    fallback = encoded & 3;
    mode = encoded >> 2;
    return true;
}

inline int16_t encodeSwitchFallback(int fallback, int mode)
{
    return fallback | (mode << 2);
}

inline uint16_t switchSlotMask(int slot, int mode)
{
    if (slot < 0 || slot > 7 || mode < SingleOutput || mode > TwoOutputs ||
        (mode == TwoOutputs && slot == 7))
        return 0;
    return uint16_t((mode == TwoOutputs ? 0x0fU : 0x03U) << (2 * slot));
}

struct Config
{
    int16_t sda;
    int16_t scl;
    uint8_t gpioCount;
    uint8_t adsCount;
    uint8_t switchCount;
    int16_t gpio[maxAnalogInputs];
    AdsInput ads[maxAnalogInputs];
    SwitchInput switches[maxSwitchInputs];
};

template<typename ChannelForPin>
const char *validateWifiPins(const Config &config, int channelsPerUnit, ChannelForPin channelForPin)
{
    if (!WmAnalogPinPolicy::wifiCompatible(config.gpio, config.gpioCount, channelsPerUnit, channelForPin))
        return "ADC2 conflicts WiFi";
    return nullptr;
}

enum Dirty : uint8_t
{
    Gpio = 1, Ads = 2, Switch = 4, Bus = 8
};

inline bool pcalAddress(int address)
{
    return (address >= 0x20 && address <= 0x27) ||
           (address >= 0x38 && address <= 0x3f) ||
           (address >= 0x70 && address <= 0x73);
}

template<typename ValidPin, typename ReservedPin>
const char *validate(const Config &config, ValidPin validPin, ReservedPin reservedPin,
                     const Config *original = nullptr)
{
    if (config.gpioCount > maxAnalogInputs || config.adsCount > maxAnalogInputs ||
        config.gpioCount + config.adsCount > maxAnalogInputs || config.switchCount > maxSwitchInputs)
        return "Too many inputs";
    const bool oldSda = original && original->sda == config.sda;
    const bool oldScl = original && original->scl == config.scl;
    if ((config.sda < 0) != (config.scl < 0) || config.sda < -1 || config.scl < -1 ||
        (config.sda >= 0 && (config.sda == config.scl ||
         (!oldSda && (!validPin(config.sda, true) || reservedPin(config.sda, true))) ||
         (!oldScl && (!validPin(config.scl, true) || reservedPin(config.scl, true))))))
        return "Invalid I2C pins";
    if ((config.adsCount || config.switchCount) && config.sda < 0)
        return "Set I2C SDA/SCL";
    for (uint8_t i = 0; i < config.gpioCount; ++i)
    {
        const int pin = config.gpio[i];
        bool oldPin = false;
        if (original)
            for (uint8_t j = 0; j < original->gpioCount; ++j)
                oldPin |= original->gpio[j] == pin;
        if ((!oldPin && (!validPin(pin, false) || reservedPin(pin, false))) ||
            pin == config.sda || pin == config.scl)
            return "Invalid or busy GPIO";
        for (uint8_t j = 0; j < i; ++j)
            if (config.gpio[j] == pin)
                return "Duplicate GPIO";
    }
    for (uint8_t i = 0; i < config.adsCount; ++i)
    {
        const auto &entry = config.ads[i];
        if (entry.address < 0x48 || entry.address > 0x4b || entry.input < 0 || entry.input > 3 ||
            entry.fallback < 172 || entry.fallback > 1811)
            return "Invalid ADS input";
    }
    uint8_t devices = 0;
    uint8_t groups = 0;
    for (uint8_t i = 0; i < config.switchCount; ++i)
    {
        const auto &entry = config.switches[i];
        if (entry.mode == TwoOutputs && entry.slot == 7)
            return "Two outputs need 1-7";
        if (!pcalAddress(entry.address) || entry.input < 0 || entry.input > 7 ||
            entry.group < 0 || entry.group > 255 || !switchSlotMask(entry.slot, entry.mode) ||
            entry.fallback < 0 || entry.fallback > 2)
            return "Invalid PCAL input";
        bool seenDevice = false;
        bool seenGroup = false;
        for (uint8_t j = 0; j < i; ++j)
        {
            const auto &other = config.switches[j];
            seenDevice |= other.address == entry.address;
            seenGroup |= other.group == entry.group;
            if (other.group == entry.group &&
                (switchSlotMask(other.slot, other.mode) & switchSlotMask(entry.slot, entry.mode)))
                return "Duplicate group/slot";
        }
        devices += !seenDevice;
        groups += !seenGroup;
    }
    if (devices > 4 || groups > 16)
        return "Too many PCALs/groups";
    return nullptr;
}

bool begin();
bool ready();
Config &staged();
void markDirty(uint8_t fields);
uint8_t dirty();
const char *save();
}
