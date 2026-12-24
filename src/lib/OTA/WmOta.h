#pragma once

#include "OTA.h"

namespace WmOta
{
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
#if defined(TARGET_TX) || defined(UNIT_TEST)
void ICACHE_RAM_ATTR pack8(OTA_Packet_s *packet, const uint32_t *channels, bool stubbornAck);
void ICACHE_RAM_ATTR packNext(OTA_Packet_s *packet, const uint32_t *channels, bool stubbornAck);
inline PackChannelData_t selectPack8(PackChannelData_t) { return &pack8; }
inline PackChannelData_t selectPackNext(PackChannelData_t) { return &packNext; }
#if defined(UNIT_TEST)
inline void setFullResNextChannelSet(bool &, bool) {}
#endif
#endif
#if defined(TARGET_RX) || defined(UNIT_TEST)
bool ICACHE_RAM_ATTR unpack(OTA_Packet_s const *packet, uint32_t *channels);
inline UnpackChannelData_t selectUnpack(UnpackChannelData_t) { return &unpack; }
#endif
#else
#if defined(TARGET_TX) || defined(UNIT_TEST)
inline PackChannelData_t selectPack8(PackChannelData_t standard) { return standard; }
inline PackChannelData_t selectPackNext(PackChannelData_t standard) { return standard; }
#if defined(UNIT_TEST)
inline void setFullResNextChannelSet(bool &current, bool next) { current = next; }
#endif
#endif
#if defined(TARGET_RX) || defined(UNIT_TEST)
inline UnpackChannelData_t selectUnpack(UnpackChannelData_t standard) { return standard; }
#endif
#endif
}

#if (defined(TARGET_TX) || defined(UNIT_TEST)) && defined(DEBUG_RCVR_LINKSTATS)
extern uint32_t OtaDebugPacketCount;
#endif
