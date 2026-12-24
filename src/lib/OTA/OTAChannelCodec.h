#pragma once

#include "OTA.h"

typedef uint32_t (*Decimate11to10_fn)(uint32_t ch11bit);

static inline uint32_t ICACHE_RAM_ATTR Decimate11to10_Limit(uint32_t ch11bit)
{
    return CRSF_to_UINT10(constrain(ch11bit, CRSF_CHANNEL_VALUE_STD_MIN, CRSF_CHANNEL_VALUE_STD_MAX));
}

static inline uint32_t ICACHE_RAM_ATTR Decimate11to10_Div2(uint32_t ch11bit)
{
    return ch11bit >> 1;
}

// Pack four 10-bit values little-endian across five bytes.
static inline void ICACHE_RAM_ATTR PackUInt11ToChannels4x10(uint32_t const * const src, OTA_Channels_4x10 * const destChannels4x10, Decimate11to10_fn decimate)
{
    const unsigned DEST_PRECISION = 10;
    uint8_t *dest = (uint8_t *)destChannels4x10;
    *dest = 0;
    unsigned destShift = 0;
    for (unsigned ch=0; ch<4; ++ch)
    {
        unsigned chVal = decimate(src[ch]);
        *dest++ |= chVal << destShift;
        unsigned srcBitsLeft = DEST_PRECISION - 8 + destShift;
        *dest = chVal >> (DEST_PRECISION - srcBitsLeft);
        destShift = srcBitsLeft;
    }
}

template<typename T>
static void UnpackChannels4x10ToUInt11(OTA_Channels_4x10 const * const srcChannels4x10, T* const dest)
{
    uint8_t const * const payload = (uint8_t const * const)srcChannels4x10;
    constexpr unsigned numOfChannels = 4;
    constexpr unsigned srcBits = 10;
    constexpr unsigned dstBits = 11;
    constexpr unsigned inputChannelMask = (1 << srcBits) - 1;
    constexpr unsigned precisionShift = dstBits - srcBits;

    // Based on Betaflight rx/crsf.cpp bitpacker_unpack.
    uint8_t bitsMerged = 0;
    uint32_t readValue = 0;
    unsigned readByteIndex = 0;
    for (uint8_t n = 0; n < numOfChannels; n++)
    {
        while (bitsMerged < srcBits)
        {
            uint8_t readByte = payload[readByteIndex++];
            readValue |= ((uint32_t) readByte) << bitsMerged;
            bitsMerged += 8;
        }
        dest[n] = (readValue & inputChannelMask) << precisionShift;
        readValue >>= srcBits;
        bitsMerged -= srcBits;
    }
}
