#pragma once

#include <stdint.h>
#include "crsf_protocol.h"
#include "WmI2cInputs.h"
#include "WmInputConfig.h"

namespace WmI2cInputs
{
constexpr uint32_t staleMs = 100;

struct Sample
{
    uint32_t at = 0;
    uint16_t value = 0;
    bool valid = false;

    bool fresh(uint32_t now) const { return valid && now - at < staleMs; }
    void update(uint16_t next, uint32_t now)
    {
        value = next;
        at = now;
        valid = true;
    }
};

#ifdef HAS_WM_I2C_INPUTS
inline uint8_t switchValue(const Sample &sample, uint8_t fallback, uint32_t now)
{
    return sample.fresh(now) ? sample.value : fallback;
}

inline uint16_t switchOutputValue(uint8_t value, uint8_t mode)
{
    if (mode == WmInputConfig::TwoOutputs)
        return value == 1 ? 1 : value == 2 ? 4 : 0;
    return value;
}

inline void recordSwitchStatus(DeviceStatus &status, uint8_t pin, const Sample &sample,
                               uint8_t fallback, uint32_t now)
{
    const uint8_t bit = 1U << pin;
    const uint8_t value = switchValue(sample, fallback, now);
    if (!sample.fresh(now))
    {
        if ((status.switchMask & bit) && status.switchValues[pin] != value)
            status.fallbackConflictMask |= bit;
        status.fallbackMask |= bit;
    }
    status.switchMask |= bit;
    status.switchValues[pin] = value;
}

struct DeviceHealth
{
    uint32_t lastRead = 0;
    bool seen = false;
    bool failed = false;

    void readOk(uint32_t now)
    {
        lastRead = now;
        seen = true;
    }

    DeviceState state(uint32_t now) const
    {
        if (seen)
            return now - lastRead < staleMs ? DeviceState::Online : DeviceState::Lost;
        return failed ? DeviceState::NoResponse : DeviceState::Checking;
    }
};
#endif

inline uint16_t adsValue(uint16_t reg)
{
    // The signed ADS1015 result is left aligned; the inputs are single-ended.
    return reg & 0x8000 ? 0 : reg >> 4;
}

inline bool isPcal8Address(int address)
{
    return WmInputConfig::pcalAddress(address);
}

inline bool stopForPcalRead(int address, bool diagnosticStop)
{
    return diagnosticStop && isPcal8Address(address);
}

struct SwitchInput
{
    Sample sample;
    uint8_t candidate = 0;
    uint8_t count = 0;

    void observe(bool up, bool down, uint32_t now)
    {
        if (!up && down)
        {
            count = 0;
            return;
        }
        const uint8_t state = !up ? 1 : down ? 2 : 0;
        if (candidate != state)
        {
            candidate = state;
            count = 0;
        }
        if (count == 3 && !sample.fresh(now))
            count = 0;
        if (count < 3)
            ++count;
        if (count == 3)
            sample.update(state, now);
    }
};

struct SwitchGroup
{
    uint8_t address;
    uint16_t word;
};

inline uint8_t encodeSwitchPayload(uint8_t *payload, const SwitchGroup *groups, uint8_t count)
{
    payload[0] = CRSF_COMMAND_SWITCH;
    payload[1] = count == 1 ? CRSF_SUBCMD_SWITCH_SET4 : CRSF_SUBCMD_SWITCH_SET4M;
    uint8_t length = 2;
    if (count > 1)
        payload[length++] = count;
    for (uint8_t i = 0; i < count; ++i)
    {
        payload[length++] = groups[i].address;
        payload[length++] = groups[i].word >> 8;
        payload[length++] = groups[i].word & 0xff;
    }
    return length;
}

template <typename Router>
inline void encodeSwitchFrame(Router &router, uint8_t *bytes, const SwitchGroup *groups, uint8_t count)
{
    auto *frame = reinterpret_cast<crsf_ext_header_t *>(bytes);
    const uint8_t payloadLength = encodeSwitchPayload(frame->payload, groups, count);
    router.SetExtendedHeaderAndCrc(frame, CRSF_FRAMETYPE_COMMAND, CRSF_EXT_FRAME_SIZE(payloadLength),
                                   CRSF_ADDRESS_BROADCAST, CRSF_ADDRESS_RADIO_TRANSMITTER);
}
}
