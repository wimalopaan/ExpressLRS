#include "EspNowMasterLink.h"

using namespace EspNowProtocol;

void EspNowMasterLink::reset(const Uid &newUid, const Mac &newMac, const uint32_t newSession, const uint32_t now)
{
    uid = newUid;
    mac = newMac;
    session = newSession;
    peers = {};
    ++generation;
    outgoing.clear();
    incoming.clear();
    channels = {};
    channelsValid = awaitingSend = replyReceived = false;
    activeSlot = NoSlot;
    phase = Phase::Startup;
    sequence = 0;
    lastCycle = now - CycleUs;
    waitStart = now;
    pendingQueueMask = 0;
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    extendedChannels = {};
    extendedValid = false;
#endif
    nextFrameId = 0;
    receivedIds.clear();
    errorCount = 0;
}

bool EspNowMasterLink::enqueue(const uint8_t *const data, const size_t size, uint8_t exclude)
{
    if (!validFrame(data, size) || isControlRcFrame(data[2]))
    {
        ++errorCount;
        return false;
    }
    const bool onlyControl = !allowsDownlink(data[2]);
    if (onlyControl && controlSlot() == NoSlot)
        return false;
    Frame frame{Span<const uint8_t>{data, size}};
    if (++nextFrameId == 0)
        ++nextFrameId;
    frame.frameId = nextFrameId;
    uint8_t recipients = peerMask();
    if (onlyControl)
        recipients &= uint8_t(1U << ControlSlot);
    if (exclude < MaxSlaves)
    {
        recipients &= ~(1U << exclude);
        if (!recipients)
            return true;
    }
    if (!outgoing.push({frame, recipients ? recipients : UnassignedRecipients}))
    {
        ++errorCount;
        return false;
    }
    return true;
}

bool EspNowMasterLink::enqueueForControl(const uint8_t *const data, const size_t size)
{
    if (!validFrame(data, size) || isControlRcFrame(data[2]))
    {
        ++errorCount;
        return false;
    }
    if (controlSlot() == NoSlot)
        return false;
    Frame frame{Span<const uint8_t>{data, size}};
    if (++nextFrameId == 0)
        ++nextFrameId;
    frame.frameId = nextFrameId;
    if (!outgoing.push({frame, uint8_t(1U << ControlSlot)}))
    {
        ++errorCount;
        return false;
    }
    return true;
}

void EspNowMasterLink::discardOutgoing()
{
    outgoing.clear();
    pendingQueueMask = 0;
}

void EspNowMasterLink::setChannels(const Frame &frame, const bool valid)
{
    channels = frame;
    if (++nextFrameId == 0)
        ++nextFrameId;
    channels.frameId = nextFrameId;
    channelsValid = valid;
}

#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
bool EspNowMasterLink::setExtendedChannels(const Frame &frame, const bool valid)
{
    if (!valid)
    {
        extendedValid = false;
        return true;
    }
    if (!validFrame(frame.data.data(), frame.size) ||
        frame.data[2] != CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED)
    {
        extendedValid = false;
        ++errorCount;
        return false;
    }
    extendedChannels = frame;
    extendedValid = true;
    return true;
}
#endif

void EspNowMasterLink::beginPacket(Packet &packet)
{
    // Discovery advertises capacity, while the registered control peer still receives cycles.
    writeMasterHeader(packet, uid, session, sequence,
                      channelsValid ? channels.channelMask : 0,
                      activeSlot, controlAllowed && controlSlot() == NoSlot, controlOnly);
    pendingQueueMask = 0;
    awaitingSend = true;
}

void EspNowMasterLink::appendQueued(Packet &packet)
{
    // The RC frame plus all appended frames must fit into the slave's receive queue.
    size_t frames = activeSlot != ControlSlot && channels.size ? 1 : 0;
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    if (activeSlot != ControlSlot && extendedValid && channelsValid)
        ++frames;
#endif
    for (uint8_t i = 0; i < outgoing.size && frames < QueueSize; ++i)
    {
        auto &entry = outgoing.at(i);
        if (entry.recipients == UnassignedRecipients)
            entry.recipients = peerMask();
        if (!(entry.recipients & (1 << activeSlot)))
            continue;
        if (!(activeSlot == ControlSlot ? packet.appendIdentified(entry.frame) : packet.append(entry.frame)))
            break;
        ++frames;
        pendingQueueMask |= uint16_t(1) << i;
    }
}

uint8_t EspNowMasterLink::peerMask() const
{
    uint8_t mask = 0;
    for (uint8_t i = 0; i < MaxSlaves; ++i)
        if (peers[i].mac != EmptyMac)
            mask |= 1 << i;
    return mask;
}

void EspNowMasterLink::discardDelivered()
{
    PendingFrame discarded;
    while (outgoing.size && outgoing.at(0).recipients == 0)
        outgoing.pop(discarded);
}

bool EspNowMasterLink::tick(const uint32_t now, Packet &packet)
{
    expire(now);
    if (awaitingSend)
        return false;
    discardDelivered();
    switch (phase)
    {
    case Phase::Startup:
        // Let outstanding replies from the previous session finish before discovery.
        if (uint32_t(now - waitStart) < ReplyTimeoutUs)
            return false;
        phase = Phase::Idle;
        break;
    case Phase::Idle:
        if (uint32_t(now - lastCycle) < CycleUs)
            return false;
        lastCycle = now;
        activeSlot = 0;
        phase = Phase::Polling;
        break;
    case Phase::WaitingForReply: {
        const uint32_t wait = replyReceived ? GuardUs : ReplyTimeoutUs;
        if (uint32_t(now - waitStart) < wait)
            return false;
        ++activeSlot;
        phase = Phase::Polling;
        break;
    }
    case Phase::Discovery:
        if (uint32_t(now - waitStart) < DiscoveryWindowUs)
            return false;
        phase = Phase::Idle;
        break;
    case Phase::Polling:
        while (activeSlot < MaxSlaves && (peers[activeSlot].mac == EmptyMac ||
               (activeSlot != ControlSlot && channels.size == 0)))
            ++activeSlot;
        ++sequence;
        if (activeSlot == MaxSlaves)
        {
            activeSlot = NoSlot;
            phase = Phase::Discovery;
        }
        else
        {
            phase = Phase::WaitingForReply;
            replyReceived = false;
        }
        waitStart = sendStarted = now;
        return buildPacket(packet);
    }
    return false;
}

bool EspNowMasterLink::buildPacket(Packet &packet)
{
    packet.destination = activeSlot == NoSlot ? Broadcast : peers[activeSlot].mac;
    beginPacket(packet);
    if (activeSlot == NoSlot)
        return true;
    if (activeSlot != ControlSlot && channels.size && !packet.append(channels))
    {
        awaitingSend = false;
        ++errorCount;
        return false;
    }
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    if (activeSlot != ControlSlot && extendedValid && channelsValid &&
        !packet.append(extendedChannels))
    {
        awaitingSend = false;
        ++errorCount;
        return false;
    }
#endif
    appendQueued(packet);
    return true;
}

void EspNowMasterLink::sent(const uint32_t now, const bool success)
{
    if (!awaitingSend)
        return;
    awaitingSend = false;
    waitStart = now;
    if (success)
    {
        if (activeSlot != NoSlot)
        {
            for (uint8_t i = 0; i < outgoing.size; ++i)
                if (pendingQueueMask & (uint16_t(1) << i))
                    outgoing.at(i).recipients &= ~(1 << activeSlot);
        }
    }
    else
    {
        ++errorCount;
    }
    pendingQueueMask = 0;
}

void EspNowMasterLink::acceptFrames(const Span<const uint8_t> frames, const uint8_t peerSlot)
{
    const auto accept = [this, peerSlot](Frame &frame) {
        const bool identified = peerSlot == ControlSlot;
        if (identified && !isControlRcFrame(frame.data[2]) && receivedIds.contains(frame.frameId))
            return;
        if (peerSlot != ControlSlot && isControlRcFrame(frame.data[2]))
        {
            ++errorCount;
            return;
        }
        if (peerSlot != ControlSlot)
            aliasOrigin(frame, peerSlot);
        frame.sourceSlot = peerSlot;
        if (!incoming.push(frame))
            ++errorCount;
        else if (identified && !isControlRcFrame(frame.data[2]))
            receivedIds.remember(frame.frameId);
    };
    if (peerSlot == ControlSlot)
        forEachIdentifiedFrame(frames, accept);
    else
        forEachFrame(frames, accept);
}

bool EspNowMasterLink::receive(const Mac &source, const uint8_t *const data, const size_t size, const uint32_t receivedAt)
{
    PacketView packet;
    if (!decodePacket(source, Span<const uint8_t>{data, size}, uid, mac, packet))
    {
        ++errorCount;
        return false;
    }
    if (packet.session != session || packet.sequence != sequence || packet.masterMac != mac)
        return false;
    if (packet.kind == Kind::Join)
        return acceptJoin(source, packet.role, receivedAt);
    return acceptReply(source, packet, receivedAt);
}

bool EspNowMasterLink::acceptJoin(const Mac &source, const Role role, const uint32_t receivedAt)
{
    if (phase != Phase::Discovery || uint32_t(receivedAt - waitStart) >= DiscoveryWindowUs)
        return false;
    if (role == Role::Control && !controlAllowed)
        return false;
    if (role == Role::Receiver && controlOnly)
        return false;
    for (uint8_t i = 0; i < MaxSlaves; ++i)
        if (peers[i].mac == source)
        {
            if ((i == ControlSlot) != (role == Role::Control))
                return false;
            if (role != Role::Control)
                return true;
            removePeer(i);
            break;
        }
    const uint8_t first = role == Role::Control ? ControlSlot : 0;
    const uint8_t end = role == Role::Control ? MaxSlaves : ControlSlot;
    for (uint8_t i = first; i < end; ++i)
    {
        Peer &peer = peers[i];
        if (peer.mac == EmptyMac)
        {
            if (role == Role::Control)
            {
                for (uint8_t j = 0; j < outgoing.size; ++j)
                    if (outgoing.at(j).recipients == UnassignedRecipients)
                        outgoing.at(j).recipients = peerMask();
                receivedIds.clear();
                ++generation;
            }
            peer.mac = source;
            peer.lastSeen = receivedAt;
            return true;
        }
    }
    ++errorCount;
    return false;
}

bool EspNowMasterLink::acceptReply(const Mac &source, const PacketView &packet, const uint32_t receivedAt)
{
    if (packet.kind != Kind::Reply || phase != Phase::WaitingForReply || packet.slot != activeSlot ||
        peers[packet.slot].mac != source || (!awaitingSend && uint32_t(receivedAt - waitStart) >= ReplyTimeoutUs))
    {
        ++errorCount;
        return false;
    }
    if (replyReceived)
        return false;
    replyReceived = true;
    waitStart = receivedAt;
    peers[packet.slot].lastSeen = receivedAt;
    acceptFrames(packet.frames, packet.slot);
    return true;
}

void EspNowMasterLink::expire(const uint32_t now)
{
    for (uint8_t i = 0; i < MaxSlaves; ++i)
    {
        if (peers[i].mac != EmptyMac && uint32_t(now - peers[i].lastSeen) >= PeerTimeoutUs)
        {
            removePeer(i);
        }
    }
}

void EspNowMasterLink::removePeer(const uint8_t slot)
{
    peers[slot] = {};
    for (uint8_t j = 0; j < outgoing.size; ++j)
        if (outgoing.at(j).recipients != UnassignedRecipients)
            outgoing.at(j).recipients &= ~(1U << slot);
    if (slot == ControlSlot)
    {
        receivedIds.clear();
        const uint8_t count = incoming.size;
        for (uint8_t i = 0; i < count; ++i)
        {
            Frame frame;
            incoming.pop(frame);
            if (frame.sourceSlot != slot)
                incoming.push(frame);
        }
        if (activeSlot == slot)
            pendingQueueMask = 0;
    }
}

void EspNowMasterLink::setControlAllowed(const bool allowed)
{
    controlAllowed = allowed;
    if (!allowed)
        removePeer(ControlSlot);
}

void EspNowMasterLink::setControlOnly(const bool only)
{
    controlOnly = only;
    if (only)
        for (uint8_t i = 0; i < ControlSlot; ++i)
        {
            if (activeSlot == i)
                pendingQueueMask = 0;
            removePeer(i);
        }
}
