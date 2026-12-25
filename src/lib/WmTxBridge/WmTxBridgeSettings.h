#pragma once

#include <stdint.h>

#ifndef WMTX_ESPNOW_TX_DBM
#define WMTX_ESPNOW_TX_DBM 10
#endif

struct WmTxBridgeSettings
{
    static constexpr uint8_t MinTxDbm = 2;
    static constexpr uint8_t MaxTxDbm = 20;
    static constexpr uint8_t DefaultTxDbm = WMTX_ESPNOW_TX_DBM;
    static_assert(DefaultTxDbm >= MinTxDbm && DefaultTxDbm <= MaxTxDbm, "Invalid TX ESP-NOW power");

    static bool validPower(uint8_t power) { return power >= MinTxDbm && power <= MaxTxDbm; }
};
