#pragma once

#include <stdint.h>
#include "crsf_protocol.h"
#include "WmI2cInputs.h"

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
    return (address >= 0x20 && address <= 0x27) ||
           (address >= 0x38 && address <= 0x3f) ||
           (address >= 0x70 && address <= 0x73);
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
}
