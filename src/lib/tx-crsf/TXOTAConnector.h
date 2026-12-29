#ifndef TX_OTA_CONNECTOR_H
#define TX_OTA_CONNECTOR_H

#include "CRSFConnector.h"
#include "FIFO.h"
#include "telemetry_protocol.h"

class TXOTAConnector final : public CRSFConnector {
public:
    TXOTAConnector();

    void forwardMessage(const crsf_header_t *message) override;
#if defined(HAS_WM_I2C_INPUTS) && defined(WMI2C_PCAL8)
    void forwardLocalSwitchMessage(const crsf_header_t *message);
#endif

    void resetOutputQueue();

    void pumpSender();

private:
    void unlockMessage();
    void queueMessage(const uint8_t *data, uint8_t length);

    static constexpr auto MSP_SERIAL_OUT_FIFO_SIZE = 256U;
    FIFO<MSP_SERIAL_OUT_FIFO_SIZE> outputQueue;
    uint8_t currentTransmissionBuffer[ELRS_DATA_UL_BUFFER] = {};
    uint8_t currentTransmissionLength = 0;
};

#endif //TX_OTA_CONNECTOR_H
