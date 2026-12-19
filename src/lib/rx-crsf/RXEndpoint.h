#ifndef RX_ENDPOINT_H
#define RX_ENDPOINT_H
#include "RxTxEndpoint.h"

#if defined(WMEXTENSION) && defined(TARGET_RX)
#include "../../src/rx_wmextension.h"
#endif

class RXEndpoint final : public RxTxEndpoint {
public:
    RXEndpoint();
    bool handleRaw(const CRSFConnector *connector, const crsf_header_t *message) override;
    void handleMessage(const crsf_header_t *message) override;

    void registerParameters() override;
    void updateParameters() override;

#if defined(WMEXTENSION) && defined(TARGET_RX)
    const MultiSwitch& multiSwitch() const;
    void registerCallback(void (*cb)(const MultiSwitch*));
#endif
private:
    void loadMappingChannelFields();
    void luaparamMappingChannelOut(propertiesCommon *item, uint8_t arg);
    void luaparamSetFailsafe(propertiesCommon *item, uint8_t arg);
#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(TARGET_RX)
    void registerEspNowParameters();
    void refreshEspNowChannel();
#endif
#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(TARGET_RX) && defined(PLATFORM_ESP32)
    void registerMultiswitchParameters();
#endif

#if defined(WMEXTENSION) && defined(TARGET_RX)
    MultiSwitch msw;
#endif
};

#endif //RX_ENDPOINT_H
