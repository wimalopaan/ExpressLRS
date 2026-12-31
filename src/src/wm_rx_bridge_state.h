#pragma once

#include <cstdint>

// Access must be serialized by the caller.
class WmRxBridgeState
{
public:
    static constexpr unsigned ChannelCount = 16;
    static constexpr uint32_t RcTimeoutUs = 100000;

    void setPeer(bool present, uint32_t generation)
    {
        if (!present || !peer || generation != peerGeneration)
        {
            haveRc = false;
            haveExtra = false;
            haveModel = false;
            for (auto &entry : origins)
                entry = 0;
        }
        peer = present;
        peerGeneration = generation;
    }

    void setModel(uint8_t id)
    {
        haveRc = false;
        haveExtra = false;
        model = id;
        haveModel = peer;
    }

    void setChannels(const uint32_t *values, bool armed, uint32_t now)
    {
        if (!peer)
            return;
        for (unsigned i = 0; i < ChannelCount; ++i)
            channels[i] = values[i];
        rcArmed = armed;
        lastRc = now;
        haveRc = true;
    }

    void setExtraChannels(const uint32_t *values, uint32_t now)
    {
        if (!peer)
            return;
        for (unsigned i = 0; i < ChannelCount; ++i)
            extraChannels[i] = values[i];
        lastExtra = now;
        haveExtra = true;
    }

    void invalidateChannels()
    {
        haveRc = false;
        haveExtra = false;
    }

    bool rcTimedOut(uint32_t now) const { return haveRc && uint32_t(now - lastRc) >= RcTimeoutUs; }

    inline __attribute__((always_inline)) void rfTentative() { rfBusy = true; }
    inline __attribute__((always_inline)) void rfConnected() { rfBusy = true; rfEverConnected = true; }
    inline __attribute__((always_inline)) void rfLost() { rfBusy = false; }

    inline __attribute__((always_inline)) bool acceptsControl(bool rfDisconnected) const
    {
        return peer && rfDisconnected && !rfBusy && !rfEverConnected;
    }
    inline __attribute__((always_inline)) bool controlAllowed() const { return !rfEverConnected; }
    uint32_t generation() const { return peerGeneration; }
    void addOrigin(uint8_t address) { origins[address / 8] |= uint8_t(1U << (address % 8)); }
    inline __attribute__((always_inline)) bool ownsOrigin(uint8_t address) const { return origins[address / 8] & uint8_t(1U << (address % 8)); }
    inline __attribute__((always_inline)) bool active(uint32_t now, uint8_t expectedModel, bool rfDisconnected) const
    {
        return acceptsControl(rfDisconnected) && haveRc &&
               uint32_t(now - lastRc) < RcTimeoutUs &&
               (expectedModel == 255 || (haveModel && ((model ^ expectedModel) & 0x3f) == 0));
    }
    inline __attribute__((always_inline)) bool armed() const { return rcArmed; }
    inline __attribute__((always_inline)) const uint32_t *data() const { return channels; }
    inline __attribute__((always_inline)) const uint32_t *extraData() const { return extraChannels; }
    inline __attribute__((always_inline)) bool extraFresh(uint32_t now) const { return haveExtra && uint32_t(now - lastExtra) < RcTimeoutUs; }

private:
    uint32_t channels[ChannelCount]{};
    uint32_t extraChannels[ChannelCount]{};
    uint8_t origins[32]{};
    uint32_t lastRc = 0;
    uint32_t lastExtra = 0;
    uint32_t peerGeneration = 0;
    uint8_t model = 0;
    bool haveRc = false;
    bool haveExtra = false;
    bool haveModel = false;
    bool peer = false;
    bool rfBusy = false;
    bool rfEverConnected = false;
    bool rcArmed = false;
};
