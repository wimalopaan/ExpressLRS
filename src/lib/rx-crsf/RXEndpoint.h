#ifndef RX_ENDPOINT_H
#define RX_ENDPOINT_H
#include "RxTxEndpoint.h"

#include "../../src/wm_rx_hooks.h"

class RXEndpoint final : public RxTxEndpoint, public WmRx::Commands {
public:
    RXEndpoint();
    bool handleRaw(const CRSFConnector *connector, const crsf_header_t *message) override;
    void handleMessage(const crsf_header_t *message) override;

    void registerParameters() override;
    void updateParameters() override;

private:
    void loadMappingChannelFields();
    void luaparamMappingChannelOut(propertiesCommon *item, uint8_t arg);
    void luaparamSetFailsafe(propertiesCommon *item, uint8_t arg);
    void registerWmParameters();
    void refreshWmParameters();
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX)
    void registerEspNowParameters();
    void refreshEspNowChannel();
#endif
#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(TARGET_RX) && defined(PLATFORM_ESP32)
    void registerMultiswitchParameters();
#endif

};

#endif //RX_ENDPOINT_H
