#include "EspNowSlaveLink.h"

using namespace EspNowProtocol;

void EspNowSlaveLink::reset(const Uid &newUid, const Mac &newMac, const uint32_t newSession, const uint32_t now)
{
    uid = newUid;
    mac = newMac;
    session = newSession;
    master = EmptyMac;
    clearFrames();
    channelsValid = masterSeen = responseSent = awaitingSend = false;
    slot = NoSlot;
    sequence = 0;
    receivedIds.clear();
    lastMaster = lastCycle = now;
    errorCount = 0;
    nextFrameId = 0;
    seedDiscoveryRandom(newSession);
}

void EspNowSlaveLink::clearFrames()
{
    discardOutgoing();
    incoming.clear();
}

bool EspNowSlaveLink::discardControlChannels(const uint8_t frameType)
{
    uint8_t index;
    if (frameType == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
        index = 0;
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    else if (frameType == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED)
        index = 1;
#endif
    else
    {
        ++errorCount;
        return false;
    }
    rcFrames[index] = {};
    rcPending[index] = false;
    if (pendingRc == index)
        pendingRc = NoSlot;
    return true;
}

bool EspNowSlaveLink::enqueue(const uint8_t *const data, const size_t size)
{
    if (!validFrame(data, size) ||
        (role == Role::Receiver && isControlRcFrame(data[2])))
    {
        ++errorCount;
        return false;
    }
    Frame frame{Span<const uint8_t>{data, size}};
    const bool identified = role == Role::Control;
    if (identified && ++nextFrameId == 0)
        ++nextFrameId;
    if (identified)
        frame.frameId = nextFrameId;
    if (role == Role::Control && isControlRcFrame(data[2]))
    {
        const uint8_t index = data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED ? 0 : 1;
        rcFrames[index] = frame;
        rcPending[index] = true;
        ++rcVersion[index];
        return true;
    }
    if (!outgoing.push(frame))
    {
        ++errorCount;
        return false;
    }
    return true;
}

void EspNowSlaveLink::beginPacket(Packet &packet)
{
    writeSlaveHeader(packet, uid, session, sequence, channelsValid, master, slot, role);
    pendingFrames = 0;
    pendingRc = NoSlot;
    awaitingSend = true;
}

void EspNowSlaveLink::appendQueued(Packet &packet)
{
    const bool identified = role == Role::Control;
    if (role == Role::Control && (rcPending[0] || rcPending[1]))
    {
        const uint8_t index = rcPending[nextRc] ? nextRc : 1 - nextRc;
        if (!packet.appendIdentified(rcFrames[index]))
        {
            ++errorCount;
            return;
        }
        pendingRc = index;
        pendingRcVersion = rcVersion[index];
    }
    for (uint8_t i = 0; i < outgoing.size && pendingFrames + (pendingRc != NoSlot ? 1 : 0) < QueueSize; ++i)
    {
        const Frame &frame = outgoing.at(i);
        const size_t prefixSize = identified ? 4 : 0;
        const size_t payloadLimit = role == Role::Control ?
            MaxPacketSize - ReplyHeaderSize : MaxReplyPayloadSize;
        if (packet.size + prefixSize + frame.size > ReplyHeaderSize + payloadLimit ||
            !(identified ? packet.appendIdentified(frame) : packet.append(frame)))
            break;
        ++pendingFrames;
    }
}

bool EspNowSlaveLink::tick(const uint32_t now, Packet &packet)
{
    expire(now);
    if (awaitingSend)
        return false;
    if (!hasMaster(now) || responseSent)
        return false;
    const uint32_t elapsed = now - lastMaster;
    const uint32_t start = ReplyStartUs + (slot == NoSlot ? joinDelay : 0);
    // Skip late starts; MAC retries already in flight are allowed to finish.
    if (elapsed < start || elapsed - start > SendWindowUs)
        return false;
    if (slot == NoSlot && !joinThisCycle)
        return false;
    responseSent = true;
    packet.destination = slot == NoSlot ? Broadcast : master;
    sendStarted = now;
    beginPacket(packet);
    if (slot != NoSlot)
        appendQueued(packet);
    return true;
}

void EspNowSlaveLink::sent(const uint32_t, const bool success)
{
    if (!awaitingSend)
        return;
    awaitingSend = false;
    if (success)
    {
        if (pendingRc != NoSlot)
        {
            if (pendingRcVersion == rcVersion[pendingRc])
                rcPending[pendingRc] = false;
            nextRc = 1 - pendingRc;
        }
        Frame discarded;
        while (pendingFrames > 0)
        {
            outgoing.pop(discarded);
            --pendingFrames;
        }
    }
    else
    {
        ++errorCount;
    }
    pendingFrames = 0;
    pendingRc = NoSlot;
}

void EspNowSlaveLink::acceptFrames(const PacketView &packet)
{
    bool first = true;
    const auto accept = [this, &packet, &first](Frame &frame) {
        const bool leadingFrame = first;
        first = false;
        const bool identified = role == Role::Control;
        if (identified && !isControlRcFrame(frame.data[2]) && receivedIds.contains(frame.frameId))
            return;
        if (frame.data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
        {
            if (!leadingFrame || !channelsValid)
                return;
            frame.channelMask = packet.channelMask;
        }
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
        if (frame.data[2] == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED &&
            (role != Role::Receiver || leadingFrame || !channelsValid))
            return;
#endif
        if (role == Role::Receiver && !unaliasDestination(frame, slot))
            return;
        if (!incoming.push(frame))
            ++errorCount;
        else if (identified && !isControlRcFrame(frame.data[2]))
            receivedIds.remember(frame.frameId);
    };
    if (role == Role::Control)
        forEachIdentifiedFrame(packet.frames, accept);
    else
        forEachFrame(packet.frames, accept);
}

bool EspNowSlaveLink::acceptMaster(const Mac &source, const PacketView &packet, const uint32_t receivedAt)
{
    expire(receivedAt);
    const bool sameIdentity = source == master && packet.session == session;
    if (hasMaster(receivedAt) && source != master)
        return false;
    if (masterSeen && source == master && packet.session == session &&
        int16_t(packet.sequence - sequence) <= 0)
        return false;
    const bool sameMaster = masterSeen && sameIdentity;
    const uint8_t newSlot = sameMaster && packet.kind == Kind::Discovery ? slot : packet.slot;
    if (role == Role::Control && !sameIdentity)
        receivedIds.clear();
    if (!sameMaster || slot != newSlot)
        clearFrames();
    master = source;
    masterSeen = true;
    session = packet.session;
    sequence = packet.sequence;
    lastMaster = receivedAt;
    slot = newSlot;
    return true;
}

bool EspNowSlaveLink::receive(const Mac &source, const uint8_t *const data, const size_t size, const uint32_t receivedAt)
{
    PacketView packet;
    if (!decodePacket(source, Span<const uint8_t>{data, size}, uid, mac, packet))
    {
        ++errorCount;
        return false;
    }
    if (packet.kind != Kind::Cycle && packet.kind != Kind::Discovery)
        return false;
    if (packet.kind == Kind::Discovery &&
        (role == Role::Control ? !packet.controlAllowed : packet.controlOnly))
        return false;
    if (packet.kind == Kind::Cycle &&
        ((packet.slot == ControlSlot) != (role == Role::Control)))
        return false;
    if (!acceptMaster(source, packet, receivedAt))
        return false;

    responseSent = packet.kind == Kind::Discovery && slot != NoSlot;
    const uint32_t random = nextDiscoveryRandom();
    joinDelay = random % 201;                  // Add 0..200 us to ReplyStartUs.
    joinThisCycle = ((random >> 16) & 3) == 0; // Join on approximately one in four discoveries.
    if (packet.kind == Kind::Cycle)
    {
        lastCycle = receivedAt;
        channelsValid = packet.channelsValid;
        acceptFrames(packet);
    }
    return true;
}

void EspNowSlaveLink::seedDiscoveryRandom(const uint32_t seed)
{
    discoveryRandom = seed;
    for (uint8_t value : mac)
        discoveryRandom = discoveryRandom * 33 + value;
    if (!discoveryRandom)
        discoveryRandom = 1;
}

uint32_t EspNowSlaveLink::nextDiscoveryRandom()
{
    // Xorshift32; each slave instance maintains its own generator state.
    discoveryRandom ^= discoveryRandom << 13;
    discoveryRandom ^= discoveryRandom >> 17;
    discoveryRandom ^= discoveryRandom << 5;
    return discoveryRandom;
}

void EspNowSlaveLink::expire(const uint32_t now)
{
    const bool masterExpired = masterSeen && !hasMaster(now);
    const bool registrationExpired = slot != NoSlot && uint32_t(now - lastCycle) >= RcTimeoutUs;
    if (masterExpired || registrationExpired)
    {
        if (masterExpired)
            masterSeen = false;
        responseSent = true;
        slot = NoSlot;
        clearFrames();
    }
}

bool EspNowSlaveLink::hasMaster(const uint32_t now) const
{
    return masterSeen && uint32_t(now - lastMaster) < RcTimeoutUs;
}

bool EspNowSlaveLink::connected(const uint32_t now) const
{
    return hasMaster(now) && slot != NoSlot && (role == Role::Control || channelsValid) &&
           uint32_t(now - lastCycle) < RcTimeoutUs;
}
