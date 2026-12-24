#if defined(WMEXTENSION) && defined(WMRGBLED_SWITCH) && defined(TARGET_RX)

#include "WmRgb.h"
#include "RXEndpoint.h"

extern RXEndpoint crsfReceiver;

namespace WmRgb
{
uint8_t statusLedCount(uint8_t count)
{
    return crsfReceiver.multiSwitch().hasLedData() ? 1 : count;
}

void updateSwitchLeds(const uint8_t *statusLeds, uint8_t count, PixelWriter writePixel)
{
    if (!crsfReceiver.multiSwitch().hasLedData())
        return;

    for (int i = 1; i < count; ++i)
    {
        const uint32_t color = crsfReceiver.multiSwitch().ledState(i - 1)
            ? crsfReceiver.multiSwitch().ledColor(i - 1) : 0;
        writePixel(statusLeds[i], color);
    }
}
}
#endif
