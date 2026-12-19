#pragma once

#include "options.h"

#ifndef WMESPNOW_CHANNEL
#define WMESPNOW_CHANNEL 1
#endif
#ifndef WMESPNOW_TX_DBM
#define WMESPNOW_TX_DBM 10
#endif

struct EspNowSettings
{
    static constexpr uint8_t MinChannel = 1;
    static constexpr uint8_t MaxChannel = 13;
    static constexpr uint8_t MinTxDbm = 2;
    static constexpr uint8_t MaxTxDbm = 20;
    static constexpr uint8_t DefaultChannel{WMESPNOW_CHANNEL};
    static constexpr uint8_t DefaultTxDbm{WMESPNOW_TX_DBM};
    static_assert(DefaultChannel >= MinChannel && DefaultChannel <= MaxChannel, "WMESPNOW_CHANNEL must be 1 to 13");
    static_assert(DefaultTxDbm >= MinTxDbm && DefaultTxDbm <= MaxTxDbm, "WMESPNOW_TX_DBM must be 2 to 20");

    // Zero selects the build default for each field independently.
    uint8_t channel = 0;
    uint8_t power = 0;
    char name[ELRSOPTS_DEVICENAME_SIZE + 1]{};

    uint8_t configuredChannel() const { return channel ? channel : DefaultChannel; }
    uint8_t configuredPower() const { return power ? power : DefaultTxDbm; }
};
