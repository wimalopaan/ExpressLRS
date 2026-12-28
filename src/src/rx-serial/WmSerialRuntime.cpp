#if defined(TARGET_RX) && defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32) && defined(WMESCAPE32_USE_SIMULTANEOUSLY)

#include "WmSerial.h"
#include "SerialESCape32.h"
#include "config.h"
#include "device.h"

namespace WmSerial
{
void reconfigureWifiSerials(RxConfig &config)
{
    if (connectionState != wifiUpdate || !reconfigureSerials)
        return;
    reconfigureSerials = false;
    if (config.GetSerial1Protocol() == PROTOCOL_SERIAL1_CRSF)
        config.SetSerial1Protocol(PROTOCOL_SERIAL1_ESCAPE32, false);
#if defined(HAS_SERIAL3)
    if (config.GetSerial2Protocol() == PROTOCOL_SERIAL1_CRSF)
        config.SetSerial2Protocol(PROTOCOL_SERIAL1_ESCAPE32, false);
#endif
    devicesTriggerEvent(EVENT_RUNTIME_RECONFIGURE_SERIAL);
}
}
#endif
