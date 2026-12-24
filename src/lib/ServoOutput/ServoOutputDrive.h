#pragma once

#include "targets.h"

enum eOutputDrive : uint8_t
{
    odDirect = 0,
    odLowSide = 1,  // low-side N-channel MOSFET: flips a signal, but switches a load the right way round
    odInverted = 2, // inverted in every mode, the pin is high while the output is off
};

static inline eOutputDrive outputDrive(uint8_t ch)
{
    if (ch < PWM_OUTPUT_DRIVE_COUNT)
    {
        const auto drive = PWM_OUTPUT_DRIVE[ch];
        if (drive == odLowSide || drive == odInverted)
            return (eOutputDrive)drive;
    }
    return odDirect;
}
