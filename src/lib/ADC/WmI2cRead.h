#pragma once

#include <stdint.h>

namespace WmI2cInputs
{
struct RegisterReadResult
{
    uint8_t txResult;
    int received;
    bool ok;
};

template<typename WireType>
RegisterReadResult readRegisterValue(WireType &wire, uint8_t address, uint8_t reg,
                                     uint8_t bytes, bool stopBeforeRead, uint16_t &value)
{
    wire.beginTransmission(address);
    wire.write(reg);
    const uint8_t txResult = wire.endTransmission(stopBeforeRead);
    int received = -1;
    if (txResult == 0)
        received = wire.requestFrom(address, bytes);
    const bool ok = txResult == 0 && received == bytes;
    if (ok)
    {
        value = wire.read();
        if (bytes == 2)
            value = (value << 8) | wire.read();
    }
    return {txResult, received, ok};
}
}
