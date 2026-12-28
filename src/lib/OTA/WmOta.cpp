#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)

#include "WmOta.h"
#include "OTAChannelCodec.h"

#include <array>

namespace WmOta
{
#if defined(TARGET_TX) || defined(UNIT_TEST)
static void ICACHE_RAM_ATTR pack(OTA_Packet8_s * const ota8, const uint32_t *channelData,
                                 bool const stubbornAck, uint8_t const g)
{
    ota8->wmRc.packetType = PACKET_TYPE_RCDATA;
    ota8->wmRc.stubbornAck = stubbornAck;
    ota8->wmRc.uplinkPowerReduced = constrain(linkStats.uplink_TX_Power / 2, 1, 4) - 1;
    const uint8_t group = (g & 0x03);
    ota8->wmRc.chGroup = group;
#if defined(UNIT_TEST)
    ota8->wmRc.isArmed = CRSF_to_BIT(channelData[4]);
#else
    ota8->wmRc.isArmed = isArmed;
#endif
#if defined(DEBUG_RCVR_LINKSTATS)
    ota8->dbg_linkstats.packetNum = OtaDebugPacketCount++;
#else
    uint8_t chSrcLow = 0;
    uint8_t chSrcHigh = 0;
    if (OtaSwitchModeCurrent == sm32chRate4)
    {
        switch(group) {
        case 0:
            chSrcLow = 0;
            chSrcHigh = 16;
            break;
        case 1:
            chSrcLow = 4;
            chSrcHigh = 20;
            break;
        case 2:
            chSrcLow = 8;
            chSrcHigh = 24;
            break;
        case 3:
            chSrcLow = 12;
            chSrcHigh = 28;
            break;
        }
    }
    else
    {
        chSrcLow = 0;
        chSrcHigh = (group > 0) ? 8 : 4;
    }
    PackUInt11ToChannels4x10(&channelData[chSrcLow], &ota8->wmRc.chLow, &Decimate11to10_Div2);
    PackUInt11ToChannels4x10(&channelData[chSrcHigh], &ota8->wmRc.chHigh, &Decimate11to10_Div2);
#endif
}

void ICACHE_RAM_ATTR pack8(OTA_Packet_s * const otaPktPtr, const uint32_t *channelData, bool const stubbornAck)
{
    pack((OTA_Packet8_s * const)otaPktPtr, channelData, stubbornAck, 0);
}

static uint8_t FullResGroup = 0;
void resetPack() { FullResGroup = 0; }

void ICACHE_RAM_ATTR packNext(OTA_Packet_s * const otaPktPtr, const uint32_t *channelData, bool const stubbornAck)
{
    pack((OTA_Packet8_s * const)otaPktPtr, channelData, stubbornAck, FullResGroup);
    FullResGroup = (FullResGroup + 1) & 0x03;
}
#endif

#if defined(TARGET_RX) || defined(UNIT_TEST)
#if defined(WMFILTER32)
struct ExpMean {
    void operator=(const uint32_t in) {
        input = in;
        if (!primed) {
            // Start at the first received value instead of ramping from MID.
            value = in;
            primed = true;
        }
    }
    bool isPrimed() const {
        return primed;
    }
    void reset() { primed = false; }
    uint32_t process() {
        value = ((1000 - w) * value + w * input) / 1000;
        return value;
    }
private:
    bool primed = false;
#if defined(WMFILTER32W)
    uint32_t w = WMFILTER32W;
#else
    uint32_t w = 500;
#endif
    uint32_t input = CRSF_CHANNEL_VALUE_MID;
    uint32_t value = CRSF_CHANNEL_VALUE_MID;
};
static std::array<ExpMean, 32> ch32Filters{};
#endif

void ICACHE_RAM_ATTR resetUnpack()
{
#if defined(WMFILTER32)
    for (auto &filter : ch32Filters)
        filter.reset();
#endif
}

bool ICACHE_RAM_ATTR unpack(OTA_Packet_s const * const otaPktPtr, uint32_t *channelData)
{
    OTA_Packet8_s const * const ota8 = (OTA_Packet8_s const * const)otaPktPtr;
    isArmed = ota8->wmRc.isArmed;

#if defined(DEBUG_RCVR_LINKSTATS)
    debugRcvrLinkstatsPacketId = ota8->dbg_linkstats.packetNum;
#else
    uint8_t chDstLow = 0;
    uint8_t chDstHigh = 0;
    if (OtaSwitchModeCurrent == sm32chRate4)
    {
        switch (ota8->wmRc.chGroup & 0x03){
        case 0:
            chDstLow = 0;
            chDstHigh = 16;
            break;
        case 1:
            chDstLow = 4;
            chDstHigh = 20;
            break;
        case 2:
            chDstLow = 8;
            chDstHigh = 24;
            break;
        case 3:
            chDstLow = 12;
            chDstHigh = 28;
            break;
        }
    }
    else
    {
        DBGLN("Up8 %d", ota8->wmRc.chGroup);
        chDstLow = 0;
        chDstHigh = (ota8->wmRc.chGroup > 0) ? 8 : 4;
#if !defined(WMFILTER32)
        channelData[13] = BIT_to_CRSF(isArmed);
#endif
    }
#if defined(WMFILTER32)
    UnpackChannels4x10ToUInt11(&ota8->wmRc.chLow, &ch32Filters[chDstLow]);
    UnpackChannels4x10ToUInt11(&ota8->wmRc.chHigh, &ch32Filters[chDstHigh]);
    for(uint8_t i = 0; i < ch32Filters.size(); ++i) {
        if (ch32Filters[i].isPrimed()) {
            channelData[i] = ch32Filters[i].process();
        }
    }
    // In 8/12-channel mode CH14 carries the unfiltered arm status.
    if (OtaSwitchModeCurrent != sm32chRate4)
        channelData[13] = BIT_to_CRSF(isArmed);
#else
    UnpackChannels4x10ToUInt11(&ota8->wmRc.chLow, &channelData[chDstLow]);
    UnpackChannels4x10ToUInt11(&ota8->wmRc.chHigh, &channelData[chDstHigh]);
#endif
#endif
    linkStats.uplink_TX_Power = constrain(2 * (ota8->wmRc.uplinkPowerReduced + 1), 1, 8);
    return ota8->wmRc.stubbornAck;
}
#endif
}
#endif
