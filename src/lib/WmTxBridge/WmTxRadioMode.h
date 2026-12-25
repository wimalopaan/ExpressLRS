#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <initializer_list>

namespace WmTxBridge
{
enum class RadioMode
{
    Invalid,
    Transmitter,
    Bridge
};

enum class StartupSource : uint8_t
{
    Unrestricted,
    Waiting,
    StoppingWifi,
    Analog,
    Wireless
};

inline void expireWirelessRc(std::atomic<uint32_t> &last, uint32_t now)
{
    const uint32_t received = last.load();
    if (received && uint32_t(now - received) > 1000000)
        last.store(0);
}

class StartupSelection
{
public:
    static constexpr uint32_t WindowMs = 3000;
    std::atomic<StartupSource> source{StartupSource::Unrestricted};

    void begin(bool enabled, uint32_t now)
    {
        started = now;
        source.store(enabled ? StartupSource::Waiting : StartupSource::Unrestricted);
    }

    bool acceptWireless(uint32_t now)
    {
        if (source.load() == StartupSource::Waiting && uint32_t(now - started) < WindowMs)
            source.store(StartupSource::Wireless);
        return source.load() == StartupSource::Wireless;
    }

    void expire(uint32_t now)
    {
        if (source.load() == StartupSource::Waiting && uint32_t(now - started) >= WindowMs)
            source.store(StartupSource::StoppingWifi);
    }

    void wifiStopped()
    {
        if (source.load() == StartupSource::StoppingWifi)
            source.store(StartupSource::Analog);
    }

    bool readyForRf(const std::atomic<bool> &analogReady, const std::atomic<uint32_t> &wirelessRcMicros) const
    {
        const auto selected = source.load();
        return selected != StartupSource::Waiting && selected != StartupSource::StoppingWifi &&
               (selected != StartupSource::Analog || analogReady.load()) &&
               (selected != StartupSource::Wireless || wirelessRcMicros.load());
    }

private:
    uint32_t started = 0;
};

inline RadioMode classifyRadioMode(const bool bridgeEnabled,
                                   const std::array<int, 5> &primary,
                                   const std::array<int, 2> &secondary,
                                   const std::initializer_list<int> optional)
{
    bool any = false;
    bool complete = true;
    for (const int pin : primary)
    {
        if (pin < -1)
            return RadioMode::Invalid;
        any |= pin >= 0;
        complete &= pin >= 0;
    }
    for (const int pin : secondary)
    {
        if (pin < -1)
            return RadioMode::Invalid;
        any |= pin >= 0;
    }
    for (const int pin : optional)
    {
        if (pin < -1)
            return RadioMode::Invalid;
        any |= pin >= 0;
    }
    const bool secondaryIncomplete = (secondary[0] >= 0) != (secondary[1] >= 0);
    if (!any)
        return bridgeEnabled ? RadioMode::Bridge : RadioMode::Invalid;
    if (!complete || secondaryIncomplete)
        return RadioMode::Invalid;
    return RadioMode::Transmitter;
}
}
