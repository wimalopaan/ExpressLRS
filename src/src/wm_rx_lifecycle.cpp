#if defined(WMEXTENSION) && defined(TARGET_RX) && (defined(WMESPNOW) || defined(WMMULTISWITCH))

#include "wm_rx_lifecycle.h"

#include "common.h"
#include "config.h"
#include "CRSFRouter.h"
#include "RxRadioMode.h"
#include "logging.h"
#if defined(WMESPNOW)
#include "options.h"
#include "rx_espnow.h"
#endif
#if defined(WMESPNOW) && defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
#include "wm_rx_websocket.h"
#endif
#if defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif
#if defined(HAS_WM_MULTISWITCH) && defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
#include "helpers.h"
extern bool webserverPreventAutoStart;
#endif

namespace WmRx
{
bool selectRadioMode()
{
#if defined(WMESPNOW)
    return EspNowConnector::selectRadioMode();
#else
    return true;
#endif
}

bool configLoaded(RxConfig &config)
{
#if defined(WMESPNOW)
    if (config.GetEspNowSettings().name[0])
        options_SetEspNowDeviceName(config.GetEspNowSettings().name);
#endif
#if defined(HAS_WM_MULTISWITCH) && defined(WMESPNOW) && defined(WMESPNOW_SLAVE)
    config.SelectMultiswitchTransport();
    if (isMultiswitchUartMode())
    {
#if defined(DEBUG_LOG)
        static NullStream silent;
        BackpackOrLogStrm = &silent;
#endif
        webserverPreventAutoStart = true;
        return true;
    }
#endif
    (void)config;
    return false;
}

void registerConnectors(CRSFRouter &router)
{
#if defined(WMESPNOW)
    if (EspNowConnector::enabled())
        router.addConnector(&espNow);
#if defined(WMRX_WEBSOCKET) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
    router.addConnector(WmRxWebSocket::connector());
#endif
#else
    (void)router;
#endif
}

void commitPending(RxConfig &config)
{
#if defined(WMESPNOW)
    if (!InBindingMode && connectionState < NO_CONFIG_SAVE_STATES)
        config.CommitEspNow();
#endif
#if defined(WMMULTISWITCH) && defined(PLATFORM_ESP32)
    if (!InBindingMode && connectionState < NO_CONFIG_SAVE_STATES)
        config.CommitMultiswitch();
#endif
    (void)config;
}
}
#endif
