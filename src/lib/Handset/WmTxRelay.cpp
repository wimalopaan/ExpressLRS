#include "WmTxRelay.h"

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRELAY)
#include "logging.h"
#include <cstring>

const crsf_header_t *WmTxRelay::mapOutgoing(const crsf_header_t *message, uint8_t size,
                                           uint8_t *buffer, const CRSFAddressMapper *mapper, GENERIC_CRC8 &crc)
{
    if (mapper && message->type >= CRSF_FRAMETYPE_DEVICE_PING)
    {
        // Other router connectors still need the original frame.
        memcpy(buffer, message, size);
        auto *const ext = (crsf_ext_header_t *)buffer;
        if (ext->type == CRSF_FRAMETYPE_DEVICE_INFO)
        {
            DBGLN("forward map: dev info from: %u, to %u", ext->orig_addr, ext->dest_addr);
        }
        ext->dest_addr = mapper->mapOutgoingAddress(ext->dest_addr);
        ext->orig_addr = mapper->mapOutgoingAddress(ext->orig_addr);
        buffer[size - 1] = crc.calc((uint8_t *)&ext->type, size - 3);
        return (const crsf_header_t *)buffer;
    }
    return message;
}

void WmTxRelay::mapIncoming(uint8_t *buffer, const CRSFAddressMapper *mapper, GENERIC_CRC8 &crc)
{
    if (buffer[2] >= CRSF_FRAMETYPE_DEVICE_PING)
    {
        DBGLN("got ext package");
        if (mapper)
        {
            auto *ext = (crsf_ext_header_t *)buffer;
            ext->dest_addr = mapper->mapIncomingAddress(ext->dest_addr);
            ext->orig_addr = mapper->mapIncomingAddress(ext->orig_addr);
            uint8_t totalLen = buffer[1] + CRSF_FRAME_NOT_COUNTED_BYTES;
            buffer[totalLen - 1] = crc.calc(&buffer[2], totalLen - 3);
        }
    }
}
#endif
