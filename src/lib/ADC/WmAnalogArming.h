#pragma once

#include <atomic>
#include <stdint.h>

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
#include "WmTxEspNow.h"
#endif

namespace WmAnalogArming
{
enum class RcInput
{
    Serial,
    SerialArmingOnly,
    Wireless,
    Other
};

enum class Policy : uint8_t { Remote, Always };

// Bind the persisted local-analog auto-arm setting to this setter after config.Load().
inline std::atomic<Policy> &policy()
{
    static std::atomic<Policy> value{Policy::Remote};
    return value;
}

inline void setPolicy(Policy value) { policy().store(value); }

inline std::atomic<bool> &localActive()
{
    static std::atomic<bool> value{true};
    return value;
}

inline void setLocalActive(bool value) { localActive().store(value); }

class SourceState
{
public:
    void observe(bool armed, uint32_t now)
    {
        state.store(armed ? 1U : now << 1, std::memory_order_release);
        last.store(now, std::memory_order_relaxed);
        seen.store(true, std::memory_order_release);
    }

    __attribute__((always_inline)) inline bool fresh(uint32_t now) const
    {
        if (!seen.load(std::memory_order_acquire))
            return false;
        if (uint32_t(now - last.load(std::memory_order_relaxed)) < 100)
            return true;
        // A racing update can be lost, conservatively treating it as absent
        // until the next RC frame.
        seen.store(false, std::memory_order_release);
        return false;
    }

    void invalidate() { seen.store(false, std::memory_order_release); }

    __attribute__((always_inline)) inline bool armed(uint32_t now)
    {
        return !fresh(now) || (state.load(std::memory_order_acquire) & 1U);
    }

private:
    std::atomic<uint32_t> state{1};
    std::atomic<uint32_t> last{0};
    mutable std::atomic<bool> seen{false};
};

__attribute__((always_inline)) inline SourceState &serialState()
{
    static SourceState state;
    return state;
}

__attribute__((always_inline)) inline SourceState &wirelessState()
{
    static SourceState state;
    return state;
}

inline bool serialInput(RcInput input)
{
    return input == RcInput::Serial || input == RcInput::SerialArmingOnly;
}

__attribute__((always_inline)) inline RcInput selected(uint32_t now);
inline std::atomic<RcInput> &appliedSource();
inline void invalidateExtended();

inline std::atomic<uint32_t> &generationCounter()
{
    static std::atomic<uint32_t> generation{0};
    return generation;
}

// Changes on a selected RC source transition or reconnection after an RC gap.
inline uint32_t remoteGeneration()
{
    return generationCounter().load(std::memory_order_acquire);
}

inline void observe(RcInput input, bool armed, uint32_t now)
{
    if (!serialInput(input) && input != RcInput::Wireless)
        return;
    const auto previous = selected(now);
    if (serialInput(input))
    {
        // Wireless RC suppressed by serial must not become selected again
        // until a new wireless base frame is actually accepted.
        wirelessState().invalidate();
        serialState().observe(armed, now);
    }
    else if (input == RcInput::Wireless)
        wirelessState().observe(armed, now);
    if (previous != selected(now))
    {
        invalidateExtended();
#if defined(PLATFORM_ESP8266)
        // RC frames are processed on the single event-loop core.
        generationCounter().store(generationCounter().load() + 1);
#else
        generationCounter().fetch_add(1, std::memory_order_acq_rel);
#endif
        if (previous == RcInput::Other)
            appliedSource().store(RcInput::Other);
    }
}

__attribute__((always_inline)) inline RcInput selected(uint32_t now)
{
    if (serialState().fresh(now))
        return RcInput::Serial;
    if (wirelessState().fresh(now))
        return RcInput::Wireless;
    return RcInput::Other;
}

// RC freshness, independent of non-RC traffic and the auto-arm policy.
inline bool hasFreshRemote(uint32_t now)
{
    return selected(now) != RcInput::Other;
}

class ExtendedState
{
public:
    void observe(uint32_t now)
    {
        last.store(now, std::memory_order_relaxed);
        seen.store(true, std::memory_order_release);
    }

    bool fresh(uint32_t now) const
    {
        return seen.load(std::memory_order_acquire) &&
               uint32_t(now - last.load(std::memory_order_relaxed)) < 1000;
    }

    void invalidate() { seen.store(false, std::memory_order_release); }

private:
    std::atomic<uint32_t> last{0};
    std::atomic<bool> seen{false};
};

inline ExtendedState &serialExtended()
{
    static ExtendedState state;
    return state;
}

inline ExtendedState &wirelessExtended()
{
    static ExtendedState state;
    return state;
}

inline void invalidateExtended()
{
    serialExtended().invalidate();
    wirelessExtended().invalidate();
}

inline void observeExtended(RcInput source, uint32_t now)
{
    if (source == RcInput::Serial)
        serialExtended().observe(now);
    else if (source == RcInput::Wireless)
        wirelessExtended().observe(now);
}

inline bool extendedFresh(RcInput source, uint32_t now)
{
    return source == RcInput::Serial ? serialExtended().fresh(now) :
           source == RcInput::Wireless ? wirelessExtended().fresh(now) : false;
}

// Unlike activeArmed(), this deliberately ignores the Always policy.
inline bool remoteDisarmed(uint32_t now)
{
    const auto source = selected(now);
    return source == RcInput::Serial ? !serialState().armed(now) :
           source == RcInput::Wireless ? !wirelessState().armed(now) : false;
}

inline std::atomic<RcInput> &appliedSource()
{
    static std::atomic<RcInput> source{RcInput::Other};
    return source;
}

inline bool sourceChanged(RcInput source)
{
#if defined(PLATFORM_ESP8266)
    const RcInput previous = appliedSource().load();
    appliedSource().store(source);
    return previous != source;
#else
    return appliedSource().exchange(source) != source;
#endif
}

__attribute__((always_inline)) inline bool wirelessSelected()
{
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG) && defined(WMESPNOW)
    return selected(millis()) == RcInput::Wireless;
#else
    return false;
#endif
}

__attribute__((always_inline)) inline bool activeArmed(uint32_t now)
{
    if (localActive().load() && policy().load() == Policy::Always)
        return true;
    const auto source = selected(now);
    return source == RcInput::Serial ? serialState().armed(now) :
           source == RcInput::Wireless ? wirelessState().armed(now) : true;
}
}
