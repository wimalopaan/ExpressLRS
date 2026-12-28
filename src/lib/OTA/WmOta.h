#pragma once

#include "OTA.h"

namespace WmOta
{
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
inline uint16_t ICACHE_RAM_ATTR fullResCrcSeed(const OTA_Packet_s &packet, uint16_t seed, bool uplink)
{
    // SYNC selects the mode before the receiver switches its RC decoder.
    if (uplink &&
        ((packet.std.type == PACKET_TYPE_SYNC && OtaSyncSwitchMode(packet.full.sync.sync) == sm32chRate4) ||
         (packet.std.type == PACKET_TYPE_RCDATA && OtaSwitchModeCurrent == sm32chRate4)))
        return seed ^ 0x8000U;
    return seed;
}

inline constexpr uint8_t migrateLegacySwitchMode(uint8_t mode, uint8_t packetSize, bool mavlink)
{
    return mode == smHybridOr16ch && packetSize == OTA8_PACKET_SIZE && !mavlink ? sm32chRate4 : mode;
}

#if defined(TARGET_TX) || defined(UNIT_TEST)
void ICACHE_RAM_ATTR pack8(OTA_Packet_s *packet, const uint32_t *channels, bool stubbornAck);
void ICACHE_RAM_ATTR packNext(OTA_Packet_s *packet, const uint32_t *channels, bool stubbornAck);
void resetPack();
inline PackChannelData_t selectPack8(PackChannelData_t) { return &pack8; }
inline PackChannelData_t selectPackNext(PackChannelData_t standard, OtaSwitchMode_e mode)
{
    resetPack();
    return mode == smHybridOr16ch ? standard : &packNext;
}
#endif
#if defined(TARGET_RX) || defined(UNIT_TEST)
bool ICACHE_RAM_ATTR unpack(OTA_Packet_s const *packet, uint32_t *channels);
void ICACHE_RAM_ATTR resetUnpack();
inline UnpackChannelData_t selectUnpack(UnpackChannelData_t standard, OtaSwitchMode_e mode)
{
    return mode == smHybridOr16ch ? standard : &unpack;
}
#endif
#else
inline uint16_t ICACHE_RAM_ATTR fullResCrcSeed(const OTA_Packet_s &, uint16_t seed, bool) { return seed; }
#if defined(TARGET_TX) || defined(UNIT_TEST)
inline PackChannelData_t selectPack8(PackChannelData_t standard) { return standard; }
inline PackChannelData_t selectPackNext(PackChannelData_t standard, OtaSwitchMode_e) { return standard; }
#endif
#if defined(TARGET_RX) || defined(UNIT_TEST)
inline void resetUnpack() {}
inline UnpackChannelData_t selectUnpack(UnpackChannelData_t standard, OtaSwitchMode_e) { return standard; }
#endif
#endif
}

#if (defined(TARGET_TX) || defined(UNIT_TEST)) && defined(DEBUG_RCVR_LINKSTATS)
extern uint32_t OtaDebugPacketCount;
#endif
