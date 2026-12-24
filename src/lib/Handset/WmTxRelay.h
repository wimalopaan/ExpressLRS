#pragma once

#include "targets.h"

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRELAY)
#include "CRSFAddressMapper.h"
#include "crc.h"

namespace WmTxRelay
{
const crsf_header_t *mapOutgoing(const crsf_header_t *message, uint8_t size,
                                 uint8_t *buffer, const CRSFAddressMapper *mapper, GENERIC_CRC8 &crc);
void mapIncoming(uint8_t *buffer, const CRSFAddressMapper *mapper, GENERIC_CRC8 &crc);
}
#endif
