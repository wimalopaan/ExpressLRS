#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace WmMultiSwitch
{
constexpr unsigned Outputs = 8;

struct Settings
{
    struct Output
    {
        uint8_t pwm = 0, duty = 100, effect = 0, onTime = 1, offTime = 2, flashes = 1, follow = 0;
    };
    struct Pattern
    {
        uint8_t mode = 0, onTime = 10, offTime = 10, next = 0, group = 0;
        std::array<uint8_t, Outputs> members{};
    };
    uint8_t physical = 0, virtualAddress = 1, virtuals = 1, dim = 0, master = 0, publish = 0;
    uint8_t failsafe = 1, failsafeMask = 0, status = 1;
    uint8_t dit = 3, dah = 6, gap = 3, letterGap = 3, wordGap = 9;
    std::array<Output, Outputs> output{};
    std::array<std::array<uint8_t, 4>, 4> groups{};
    std::array<Pattern, 4> patterns{};
    std::array<std::array<char, 15>, 4> texts{{{{'S', 'O', 'S'}}}};
    uint8_t fourStateMask = 0;
};

struct Packet
{
    uint8_t command = 0, address = 0, value = 0;
};

class UartLink
{
public:
    void refresh(uint32_t now) { last = now; seen = true; }
    bool active(uint32_t now)
    {
        if (seen && now - last >= 1000U) seen = false;
        return seen;
    }

private:
    uint32_t last = 0;
    bool seen = false;
};

class BootTransportButton
{
public:
    BootTransportButton(uint32_t now, bool down)
        : changedAt(now), raw(down), stable(down), ready(!down) {}

    bool pressedAndReleased(uint32_t now, bool down)
    {
        if (down != raw)
        {
            changedAt = now;
            raw = down;
        }
        if (down == stable || now - changedAt < 25U) return false;
        stable = down;
        if (down)
        {
            pressedAt = now;
            return false;
        }
        const bool toggle = ready && now - pressedAt < 500U;
        ready = true;
        return toggle;
    }

private:
    uint32_t changedAt;
    uint32_t pressedAt = 0;
    bool raw;
    bool stable;
    bool ready;
};

class Engine
{
public:
    enum : uint8_t { Set = 1, Prop = 2, Set4 = 7, Set4M = 9, Start = 0x11, Stop = 0x12, Mirror = 0x13 };
    static bool addressedCommand(const Settings &settings, const uint8_t *payload, size_t size);
    void configure(const Settings &settings);
    bool command(const uint8_t *payload, size_t size, bool broadcast, uint32_t now);
    void operate(unsigned output, bool on);
    void test(unsigned index, bool on, uint32_t now);
    void tick(uint32_t now, bool connected, uint8_t enabled);
    bool pop(Packet &packet);
    const std::array<uint8_t, Outputs> &duties() const { return levels; }

private:
    struct OutputState
    {
        bool on = false, started = false, fourState = false, blink = false;
        uint8_t remote = 0, letter = 0, symbol = 0, phase = 0;
        uint32_t start = 0, deadline = 0;
    };
    struct PatternState
    {
        uint8_t phase = 0, index = 0;
        bool forward = true;
        uint32_t deadline = 0;
    };
    Settings settings{};
    std::array<OutputState, Outputs> outputs{};
    std::array<PatternState, 4> patterns{};
    std::array<uint8_t, Outputs> levels{};
    std::array<Packet, 12> messages{};
    std::array<char, 64> text{};
    uint8_t count = 0, globalDuty = 100, lastMask = 0;
    bool active = false, published = false;

    void emit(uint8_t command, uint8_t address, uint8_t value = 0);
    void set(uint8_t address, unsigned index, unsigned value, unsigned width, uint32_t now);
    bool reserved(unsigned index) const;
    void start(unsigned index, uint32_t now, bool chained);
    void stop(unsigned index, bool propagate);
    void advance(unsigned index, uint32_t now);
    uint8_t level(unsigned index, uint32_t now);
    bool morse(OutputState &state, uint32_t now);
};
}
