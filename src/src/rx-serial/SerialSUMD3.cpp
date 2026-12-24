#include "SerialSUMD3.h"

#if defined(WMEXTENSION)

#include "common.h"
#include "crsf_protocol.h"
#include "device.h"

constexpr auto SUMD_CALLBACK_INTERVAL_MS = 10;

#define SUMD3_HEADER_SIZE		3														// 3 Bytes header
#define SUMD3_DATA_SIZE	        (16*2)													// 2 Bytes per channel
#define SUMD3_CMD_SIZE	        4													//
#define SUMD3_CRC_SIZE			2														// 16 bit CRC
#define SUMD3_FRAME_LEN	(SUMD3_HEADER_SIZE + SUMD3_DATA_SIZE + SUMD3_CMD_SIZE + SUMD3_CRC_SIZE)

uint32_t SerialSUMD3::sendRCFrame(const bool frameAvailable, const bool frameMissed,
                                  uint32_t* const channelData)
{
    static_assert(SUMD3_FRAME_LEN == 41);

    if (!frameAvailable) {
        return DURATION_IMMEDIATELY;
    }

    uint8_t outBuffer[SUMD3_FRAME_LEN];

    outBuffer[0] = 0xA8;    // Graupner
    outBuffer[1] = 0x03;	// SUMD3 (failsafe never set, ELRS just stops sending frames)
    outBuffer[2] = 18; 		// 16CH (18 words = 16 channels + 4 bytes)

    switch(state) {
    case State::CH1_16:
        composeFrame(0x02, channelData, outBuffer);
        state = State::CH1_8_17_24;
        break;
    case State::CH1_8_17_24:
        composeFrame(0x03, channelData, outBuffer);
        state = State::CH1_8_25_32;
        break;
    case State::CH1_8_25_32:
        composeFrame(0x04, channelData, outBuffer);
        state = State::CH1_12_SW;
        break;
    case State::CH1_12_SW:
        composeFrame(0x05, channelData, outBuffer);
        state = State::CH1_16;
        break;
    }

    uint16_t crc = crc2Byte.calc(outBuffer, (SUMD3_HEADER_SIZE + SUMD3_DATA_SIZE + SUMD3_CMD_SIZE), 0);
    outBuffer[39] = (uint8_t)(crc >> 8);
    outBuffer[40] = (uint8_t)(crc & 0x00ff);

    _outputPort->write(outBuffer, sizeof(outBuffer));

    return SUMD_CALLBACK_INTERVAL_MS;
}

void SerialSUMD3::composeFrame(const uint8_t fCode, const uint32_t* const channelData, uint8_t* const data) {
#if defined(WMSUMDV3_SWAP)
    const uint8_t cflags = 0b10;
#else
    const uint8_t cflags = switches.channelFlags();
#endif
    uint8_t i = 3;
    if (fCode == 0x02) {
        for(uint8_t c = 0; c < 16; c++) {
            if (cflags & 0b10) {
                const uint16_t us = (CRSF_to_US(channelData[c + CRSF_NUM_CHANNELS]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
            else {
                const uint16_t us = (CRSF_to_US(channelData[c]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
    }
    else if (fCode == 0x03) {
        if (cflags & 0b10) {
            for(uint8_t c = 0; c < 8; c++) {
                const uint16_t us = (CRSF_to_US(channelData[c + CRSF_NUM_CHANNELS]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
            for(uint8_t c = 16; c < 24; c++) {
                const uint16_t us = (CRSF_to_US(channelData[c - 16]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
        else {
            for(uint8_t c = 0; c < 8; c++) {
                const uint16_t us = (CRSF_to_US(channelData[c]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
            for(uint8_t c = 16; c < 24; c++) {
                const uint16_t us = (CRSF_to_US(channelData[c]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
    }
    else if (fCode == 0x04) {
        if (cflags & 0b10) {
            for(uint8_t c = 0; c < 8; ++c) {
                const uint16_t us = (CRSF_to_US(channelData[c + CRSF_NUM_CHANNELS]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
            for(uint8_t c = 24; c < 32; ++c) {
                const uint16_t us = (CRSF_to_US(channelData[c - 24 + 8]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
        else {
            for(uint8_t c = 0; c < 8; ++c) {
                const uint16_t us = (CRSF_to_US(channelData[c]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
            for(uint8_t c = 24; c < 32; ++c) {
                const uint16_t us = (CRSF_to_US(channelData[c - 24 + 24]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
    }
    else if (fCode == 0x05) {
        if (cflags & 0b10) {
            for(uint8_t c = 0; c < 12; ++c) {
                const uint16_t us = (CRSF_to_US(channelData[c + CRSF_NUM_CHANNELS]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
        else {
            for(uint8_t c = 0; c < 12; ++c) {
                const uint16_t us = (CRSF_to_US(channelData[c]) << 3);
                data[i++] = us >> 8;
                data[i++] = us & 0x00ff;
            }
        }
        for (uint8_t group = 0; group < 8; ++group) {
#ifdef WMSUMDV3_SWITCH
            data[i++] = switches.switches()[group ^ 1];
#else
            data[i++] = 0;
#endif
        }
    }
    data[i++] = fCode;
    data[i++] = 0; // aging counter
    data[i++] = 0; // mode
    data[i++] = 0; // sub
}

#endif
