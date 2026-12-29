#pragma once

#include <stdint.h>

namespace WmI2cDiagnostics
{
struct Transaction
{
    uint32_t elapsedUs = 0;
    uint8_t address = 0;
    uint8_t reg = 0;
    uint8_t txResult = 0;
    int16_t received = -1;
    uint8_t expected = 0;
    char operation = 0;
};

struct Counters
{
    uint32_t i2cMaxUs = 0;
    uint32_t i2cErrors = 0;
    uint32_t uartCrcErrors = 0;
    uint32_t uartWatchdogs = 0;
    uint32_t uartMaxPending = 0;
    Transaction slowest;
};

inline Counters &counters()
{
    static Counters value;
    return value;
}

inline void recordI2c(uint32_t elapsedUs, bool ok, uint8_t address, uint8_t reg,
                      char operation, uint8_t txResult, int received, uint8_t expected)
{
    auto &value = counters();
    if (!value.slowest.operation || elapsedUs > value.i2cMaxUs)
    {
        value.i2cMaxUs = elapsedUs;
        value.slowest.elapsedUs = elapsedUs;
        value.slowest.address = address;
        value.slowest.reg = reg;
        value.slowest.operation = operation;
        value.slowest.txResult = txResult;
        value.slowest.received = received;
        value.slowest.expected = expected;
    }
    if (!ok)
        ++value.i2cErrors;
}

inline void recordUartPending(uint32_t pending)
{
    auto &value = counters();
    if (pending > value.uartMaxPending)
        value.uartMaxPending = pending;
}
}
