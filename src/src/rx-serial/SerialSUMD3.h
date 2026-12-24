#pragma once

#include "SerialIO.h"
#include "crc.h"

#if defined(WMEXTENSION)
#include "../rx_wmextension.h"

class SerialSUMD3 : public SerialIO {
public:
    explicit SerialSUMD3(Stream &out, Stream &in, const MultiSwitch &switches)
        : SerialIO(&out, &in), switches(switches) { crc2Byte.init(16, 0x1021); }
    virtual ~SerialSUMD3() {}

    uint32_t sendRCFrame(bool frameAvailable, bool frameMissed, uint32_t* channelData) override;
private:
    const MultiSwitch &switches;
    Crc2Byte crc2Byte {};
    void processBytes(uint8_t *bytes, uint16_t size) override {};

    enum class State : uint8_t {CH1_16, CH1_8_17_24, CH1_8_25_32, CH1_12_SW};

    void composeFrame(const uint8_t, const uint32_t* const channels, uint8_t* data);

    State state = State::CH1_16;
};
#endif
