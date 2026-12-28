#pragma once
#include "SerialIO.h"

#include "CRSFParser.h"
#include "CRSFRouter.h"
#include "WmCrsfOutput.h"

class SerialCRSF final : public SerialIO, public CRSFConnector {
public:
    explicit SerialCRSF(Stream &out, Stream &in, bool multiswitchInput = false)
        : SerialIO(&out, &in), multiswitchInput(multiswitchInput)
    {
        crsfRouter.addConnector(this);
    }
    ~SerialCRSF() override
    {
        crsfRouter.removeConnector(this);
    }

    uint32_t sendRCFrame(bool frameAvailable, bool frameMissed, uint32_t *channelData) override;
    void forwardMessage(const crsf_header_t *message) override;

    bool sendImmediateRC() override { return true; }

private:
    const bool multiswitchInput;
    CRSFParser crsfParser;
    WmCrsfOutput::Frames outputFrames;

    void processBytes(uint8_t *bytes, uint16_t size) override;
    void sendChannelFrame(uint32_t *channelData, bool high);
};
