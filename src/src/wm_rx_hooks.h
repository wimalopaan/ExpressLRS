#pragma once

#include "crsf_protocol.h"
#if defined(WMEXTENSION) && defined(TARGET_RX)
#include "rx_wmextension.h"
#endif

class CRSFConnector;

namespace WmRx
{
class Commands
{
public:
#if defined(WMEXTENSION) && defined(TARGET_RX)
    bool handleWmRaw(const CRSFConnector *connector, const crsf_header_t *message);
    bool handleWmMessage(const crsf_header_t *message);
    const MultiSwitch &multiSwitch() const { return msw; }
    void registerCallback(void (*callback)(const MultiSwitch *));

private:
    MultiSwitch msw;
#else
    bool handleWmRaw(const CRSFConnector *, const crsf_header_t *) { return false; }
    bool handleWmMessage(const crsf_header_t *) { return false; }
#endif
};
}
