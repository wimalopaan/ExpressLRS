#pragma once

#include <stdint.h>

namespace WmI2cInputs
{
constexpr uint8_t scanAddressCount = 24;

inline uint8_t scanAddress(uint8_t index)
{
    if (index < 8) return 0x20 + index;
    if (index < 16) return 0x38 + index - 8;
    if (index < 20) return 0x48 + index - 16;
    return 0x70 + index - 20;
}

enum class ScanState : uint8_t
{
    NotRun, Running, Complete, Error, NoBus, Inactive, Armed, Canceled
};

struct ScanStatus
{
    ScanState state;
    uint32_t acknowledged;
    uint8_t checked;
    uint8_t errorAddress;
    uint8_t errorCode;
};

class AddressScan
{
public:
    void start(bool bus, bool active, bool armed)
    {
        result = {};
        result.state = !bus ? ScanState::NoBus : !active ? ScanState::Inactive :
                       armed ? ScanState::Armed : ScanState::Running;
    }

    void cancel()
    {
        if (result.state == ScanState::Running)
            result.state = ScanState::Canceled;
    }

    template<typename WireType>
    void poll(WireType &wire, bool bus, bool active, bool armed)
    {
        if (result.state != ScanState::Running)
            return;
        if (!bus || !active || armed)
        {
            result.state = !bus ? ScanState::NoBus : !active ? ScanState::Inactive : ScanState::Armed;
            return;
        }
        const uint8_t address = scanAddress(result.checked);
        wire.beginTransmission(address);
        const uint8_t code = wire.endTransmission();
        if (code == 0)
            result.acknowledged |= 1UL << result.checked;
        ++result.checked;
        if (code != 0 && code != 2)
        {
            result.errorAddress = address;
            result.errorCode = code;
            result.state = ScanState::Error;
        }
        else if (result.checked == scanAddressCount)
            result.state = ScanState::Complete;
    }

    const ScanStatus &status() const { return result; }

private:
    ScanStatus result = {};
};
}
