#pragma once

#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRX_WEBSOCKET) && \
    defined(TARGET_RX) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)
#include "CRSFConnector.h"

namespace WmRxWebSocket
{
CRSFConnector *connector();
bool start(uint8_t channel);
void stop();
void poll();
}
#endif
