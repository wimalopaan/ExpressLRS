#pragma once

#include <stdint.h>
#include "device.h"

namespace WmRgb
{
using PixelWriter = void (*)(int index, uint32_t color);

#if defined(WMEXTENSION) && defined(WMRGBLED_SWITCH) && defined(TARGET_RX)
uint8_t statusLedCount(uint8_t count);
void updateSwitchLeds(const uint8_t *statusLeds, uint8_t count, PixelWriter writePixel);
static inline int connectedUpdateInterval(int normalInterval) { return 2 * normalInterval; }
#else
static inline uint8_t statusLedCount(uint8_t count) { return count; }
static inline void updateSwitchLeds(const uint8_t *, uint8_t, PixelWriter) {}
static inline int connectedUpdateInterval(int) { return DURATION_NEVER; }
#endif
}
