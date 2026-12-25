#include "EspNowProtocol.h"

#include <cstring>

#include "crc.h"

namespace EspNowProtocol
{
const Mac Broadcast = {{0xff, 0xff, 0xff, 0xff, 0xff, 0xff}};
const Mac EmptyMac{};

namespace
{
GENERIC_CRC8 crc(CRSF_CRC_POLY);
constexpr uint8_t ControlAllowedFlag = 0x04;
constexpr uint8_t ControlOnlyFlag = 0x08;
}

uint16_t read16(const uint8_t *const data)
{
    return uint16_t(data[0]) | (uint16_t(data[1]) << 8);
}

uint32_t read32(const uint8_t *const data)
{
    return uint32_t(data[0]) | (uint32_t(data[1]) << 8) | (uint32_t(data[2]) << 16) | (uint32_t(data[3]) << 24);
}

uint8_t slaveAddress(const uint8_t index)
{
    return index < MaxSlaves ? SlaveAddressBase + index : 0;
}

bool validFrame(const uint8_t *const data, const size_t size)
{
    if (!data || size < 4 || size > CRSF_MAX_PACKET_LEN || size_t(data[1]) + 2 != size)
        return false;
    if (data[2] >= CRSF_FRAMETYPE_DEVICE_PING && size < 6)
        return false;
    if (data[2] == CRSF_FRAMETYPE_HEARTBEAT && size != 6)
        return false;
    if (data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED && size != 26 && size != 27)
        return false;
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    if (data[2] == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED && size != 26 && size != 27)
        return false;
#endif
    return crc.calc(data + 2, size - 3) == data[size - 1];
}

void updateCrc(Frame &frame)
{
    frame.data[frame.size - 1] = crc.calc(frame.data.data() + 2, frame.size - 3);
}

Frame packChannels(const uint32_t *const channels, const bool armed)
{
    constexpr size_t ChannelBytes = RcChannels * 11 / 8;
    Frame frame;
    frame.size = ChannelBytes + 5;
    frame.data[0] = CRSF_SYNC_BYTE;
    frame.data[1] = frame.size - 2;
    frame.data[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    uint32_t accumulator = 0;
    unsigned bits = 0;
    uint8_t *output = frame.data.data() + 3;
    for (unsigned i = 0; i < RcChannels; ++i)
    {
        const uint32_t value = channels[i];
        if (value != CRSF_CHANNEL_VALUE_UNSET)
            frame.channelMask |= uint16_t(1) << i;
        accumulator |= ((value == CRSF_CHANNEL_VALUE_UNSET ? CRSF_CHANNEL_VALUE_EXT_MIN : value) & 0x7ff) << bits;
        bits += 11;
        while (bits >= 8)
        {
            *output++ = accumulator;
            accumulator >>= 8;
            bits -= 8;
        }
    }
    *output = armed ? CRSF_CHANNELS_STATUS_ARMED : 0;
    updateCrc(frame);
    return frame;
}

bool unpackChannels(const Frame &frame, uint32_t *const channels)
{
    constexpr unsigned Aux1 = 4;
    uint32_t accumulator = 0;
    unsigned bits = 0;
    const uint8_t *input = frame.data.data() + 3;
    for (unsigned i = 0; i < RcChannels; ++i)
    {
        while (bits < 11)
        {
            accumulator |= uint32_t(*input++) << bits;
            bits += 8;
        }
        channels[i] = (frame.channelMask & (uint16_t(1) << i)) ? accumulator & 0x7ff : CRSF_CHANNEL_VALUE_UNSET;
        accumulator >>= 11;
        bits -= 11;
    }
    // Without a status byte, or in CH5 arming mode, AUX1 carries the arm switch.
    if (frame.size == 26 || (*input & CRSF_CHANNELS_STATUS_ARMING_MODE_CH5))
        return channels[Aux1] != CRSF_CHANNEL_VALUE_UNSET && CRSF_to_BIT(channels[Aux1]);
    return *input & CRSF_CHANNELS_STATUS_ARMED;
}

void aliasOrigin(Frame &frame, const uint8_t slot)
{
    const uint8_t type = frame.data[2];
    if ((type >= CRSF_FRAMETYPE_DEVICE_PING || type == CRSF_FRAMETYPE_HEARTBEAT) &&
        frame.data[4] == CRSF_ADDRESS_CRSF_RECEIVER)
    {
        frame.data[4] = slaveAddress(slot);
        updateCrc(frame);
    }
}

bool unaliasDestination(Frame &frame, const uint8_t slot)
{
    if (frame.data[2] < CRSF_FRAMETYPE_DEVICE_PING)
        return true;
    if (frame.data[3] == CRSF_ADDRESS_CRSF_RECEIVER)
        return false;
    for (uint8_t i = 0; i < MaxSlaves; ++i)
    {
        if (frame.data[3] == slaveAddress(i))
        {
            if (i != slot)
                return false;
            const bool hasCommandCrc = frame.data[2] == CRSF_FRAMETYPE_COMMAND && frame.size >= 8 &&
                crsfCommandCrc(frame.data.data() + 2, frame.size - 4) == frame.data[frame.size - 2];
            frame.data[3] = CRSF_ADDRESS_CRSF_RECEIVER;
            if (hasCommandCrc)
                frame.data[frame.size - 2] = crsfCommandCrc(frame.data.data() + 2, frame.size - 4);
            updateCrc(frame);
            return true;
        }
    }
    return true;
}

bool validateFrames(const uint8_t *data, size_t size)
{
    while (size)
    {
        if (size < 4)
            return false;
        const size_t frameSize = size_t(data[1]) + 2;
        if (frameSize > size || !validFrame(data, frameSize))
            return false;
        size -= frameSize;
        data += frameSize;
    }
    return true;
}

bool validateIdentifiedFrames(const uint8_t *data, size_t size)
{
    while (size)
    {
        if (size < 8 || read32(data) == 0)
            return false;
        data += 4;
        size -= 4;
        const size_t frameSize = size_t(data[1]) + 2;
        if (frameSize > size || !validFrame(data, frameSize))
            return false;
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
        if (data[2] == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED && frameSize != 26 && frameSize != 27)
            return false;
#endif
        data += frameSize;
        size -= frameSize;
    }
    return true;
}

bool isControlRcFrame(const uint8_t type)
{
    return type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
        || type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED
#endif
        ;
}

bool decodePacket(const Mac &source, const Span<const uint8_t> bytes, const Uid &uid, const Mac &ownMac, PacketView &packet)
{
    if (bytes.data() == nullptr || bytes.size() < HeaderSize || bytes.size() > MaxPacketSize ||
        bytes[0] != 'E' || bytes[1] != 'N' || bytes[2] != Version ||
        std::memcmp(bytes.data() + 4, uid.data(), uid.size()) ||
        source == EmptyMac || (source[0] & 1) || source == ownMac)
        return false;

    PacketView decoded;
    decoded.kind = static_cast<Kind>(bytes[3]);
    decoded.session = read32(bytes.data() + 10);
    decoded.sequence = read16(bytes.data() + 14);
    decoded.channelsValid = (bytes[16] & 1) != 0;
    if (bytes[16] & 2)
        decoded.role = Role::Control;
    if ((bytes[16] & 0xf0) ||
        (decoded.kind != Kind::Discovery && (bytes[16] & (ControlAllowedFlag | ControlOnlyFlag))) ||
        ((decoded.kind == Kind::Discovery || decoded.kind == Kind::Cycle) && (bytes[16] & 2)))
        return false;
    decoded.controlAllowed = (bytes[16] & ControlAllowedFlag) != 0;
    decoded.controlOnly = (bytes[16] & ControlOnlyFlag) != 0;
    size_t frameOffset = HeaderSize;
    switch (decoded.kind)
    {
    case Kind::Discovery:
        if (bytes.size() != HeaderSize)
            return false;
        break;
    case Kind::Cycle:
        if (bytes.size() < CycleHeaderSize || bytes[HeaderSize] >= MaxSlaves ||
            (bytes[HeaderSize] != ControlSlot && bytes.size() < CycleHeaderSize + 26))
            return false;
        decoded.slot = bytes[HeaderSize];
        decoded.channelMask = read16(bytes.data() + HeaderSize + 1);
        if (decoded.channelsValid != (decoded.channelMask != 0))
            return false;
        frameOffset = CycleHeaderSize;
        break;
    case Kind::Reply:
    case Kind::Join:
        if (bytes.size() < ReplyHeaderSize)
            return false;
        std::memcpy(decoded.masterMac.data(), bytes.data() + HeaderSize, decoded.masterMac.size());
        decoded.slot = bytes[ReplyHeaderSize - 1];
        if ((decoded.kind == Kind::Join && (bytes.size() != ReplyHeaderSize || decoded.slot != NoSlot)) ||
            (decoded.kind == Kind::Reply && decoded.slot >= MaxSlaves) ||
            (decoded.kind == Kind::Reply &&
             (decoded.role == Role::Control) != (decoded.slot == ControlSlot)))
            return false;
        frameOffset = ReplyHeaderSize;
        break;
    default:
        return false;
    }
    decoded.frames = Span<const uint8_t>{bytes.data() + frameOffset, bytes.size() - frameOffset};
    const bool identifiedFrames = (decoded.kind == Kind::Reply && decoded.role == Role::Control) ||
        (decoded.kind == Kind::Cycle && decoded.slot == ControlSlot);
    if (!(identifiedFrames ? validateIdentifiedFrames(decoded.frames.data(), decoded.frames.size()) :
                             validateFrames(decoded.frames.data(), decoded.frames.size())) ||
        (decoded.kind == Kind::Cycle && decoded.slot != ControlSlot &&
         decoded.frames[2] != CRSF_FRAMETYPE_RC_CHANNELS_PACKED))
        return false;

    packet = decoded;
    return true;
}

void writeHeader(Packet &packet, const Kind kind, const Uid &uid, const uint32_t session, const uint16_t sequence, const bool channelsValid)
{
    packet.data[0] = 'E';
    packet.data[1] = 'N';
    packet.data[2] = Version;
    packet.data[3] = static_cast<uint8_t>(kind);
    std::memcpy(packet.data.data() + 4, uid.data(), uid.size());
    for (uint8_t i = 0; i < 4; ++i)
        packet.data[10 + i] = session >> (i * 8);
    packet.data[14] = sequence;
    packet.data[15] = sequence >> 8;
    packet.data[16] = channelsValid ? 1 : 0;
    packet.size = HeaderSize;
}

void writeMasterHeader(Packet &packet, const Uid &uid, const uint32_t session, const uint16_t sequence, const uint16_t channelMask, const uint8_t slot, const bool controlAllowed, const bool controlOnly)
{
    writeHeader(packet, slot == NoSlot ? Kind::Discovery : Kind::Cycle, uid, session, sequence, channelMask != 0);
    if (slot == NoSlot)
        packet.data[16] |= (controlAllowed ? ControlAllowedFlag : 0) | (controlOnly ? ControlOnlyFlag : 0);
    if (slot != NoSlot)
    {
        packet.data[packet.size++] = slot;
        packet.data[packet.size++] = channelMask;
        packet.data[packet.size++] = channelMask >> 8;
    }
}

void writeSlaveHeader(Packet &packet, const Uid &uid, const uint32_t session, const uint16_t sequence, const bool channelsValid, const Mac &masterMac, const uint8_t slot, const Role role)
{
    writeHeader(packet, slot == NoSlot ? Kind::Join : Kind::Reply, uid, session, sequence, channelsValid);
    if (role == Role::Control)
        packet.data[16] |= 2;
    std::memcpy(packet.data.data() + packet.size, masterMac.data(), masterMac.size());
    packet.size += masterMac.size();
    packet.data[packet.size++] = slot;
}
} // namespace EspNowProtocol
