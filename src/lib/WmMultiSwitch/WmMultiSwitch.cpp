#include "WmMultiSwitch.h"

#include <algorithm>
#if defined(WMEXTENSION) && defined(TARGET_RX) && (defined(WMSUMDV3_SWITCH) || defined(WMRGBLED_SWITCH))
#include "../../src/rx_wmextension.h"
#endif

namespace WmMultiSwitch
{
namespace
{
bool reached(uint32_t now, uint32_t deadline) { return int32_t(now - deadline) >= 0; }

bool isLocalAddress(const Settings &settings, uint8_t address)
{
#if defined(WMEXTENSION) && defined(TARGET_RX) && (defined(WMSUMDV3_SWITCH) || defined(WMRGBLED_SWITCH))
    if (MultiSwitch::reservesAddress(address)) return false;
#endif
    return address == settings.physical || address == settings.virtualAddress;
}

const char *morseCode(char ch)
{
    static const char *const letters[] = {
        ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---",
        "-.-", ".-..", "--", "-.", "---", ".--.", "--.-", ".-.", "...", "-",
        "..-", "...-", ".--", "-..-", "-.--", "--.."};
    static const char *const digits[] = {
        "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----."};
    if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
    if (ch >= 'A' && ch <= 'Z') return letters[ch - 'A'];
    if (ch >= '0' && ch <= '9') return digits[ch - '0'];
    switch (ch)
    {
    case '.': return ".-.-.-";
    case ',': return "--..--";
    case ':': return "---...";
    case ';': return "-.-.-.";
    case '?': return "..--..";
    case '!': return "-.-.--";
    case '-': return "-....-";
    case '=': return "-...-";
    case '+': return ".-.-.";
    default: return "";
    }
}
}

void Engine::configure(const Settings &value)
{
    settings = value;
    for (auto &pattern : settings.patterns)
    {
        unsigned size = 0;
        for (uint8_t member : pattern.members)
            if (member && member <= Outputs && !settings.output[member - 1].follow)
                pattern.members[size++] = member;
        std::fill(pattern.members.begin() + size, pattern.members.end(), 0);
    }
    text.fill(0);
    unsigned pos = 0;
    for (const auto &field : settings.texts)
    {
        auto end = std::find(field.begin(), field.end(), '\0');
        if (std::all_of(field.begin(), end, [](char ch) { return ch == ' '; })) continue;
        if (pos) text[pos++] = ' ';
        pos = std::copy(field.begin(), end, text.begin() + pos) - text.begin();
    }
    outputs = {};
    for (unsigned i = 0; i < Outputs; ++i)
        if (settings.output[i].pwm != 2) outputs[i].remote = settings.output[i].duty;
    patterns = {};
    levels = {};
    count = 0;
    globalDuty = 100;
    active = published = false;
}

void Engine::operate(unsigned index, bool on)
{
    if (index >= Outputs) return;
    auto &state = outputs[index];
    if (state.on == on && !state.fourState) return;
    state.on = on;
    state.fourState = false;
    state.started = false;
    state.phase = 0;
}

void Engine::test(unsigned index, bool on, uint32_t now)
{
    if (index < Outputs)
    {
        if (settings.output[index].pwm == 2) outputs[index].remote = on ? settings.output[index].duty : 0;
        operate(index, on);
    }
    else if (index - Outputs < patterns.size())
    {
        if (on) start(index - Outputs, now, true);
        else stop(index - Outputs, false);
    }
}

bool Engine::reserved(unsigned index) const
{
    for (const auto &pattern : settings.patterns)
        if (pattern.mode && std::find(pattern.members.begin(), pattern.members.end(), index + 1) != pattern.members.end())
            return true;
    return false;
}

void Engine::set(uint8_t address, unsigned index, unsigned value, unsigned width, uint32_t now)
{
    const bool on = value != 0;
    if (address == settings.physical)
    {
        if (reserved(index) || settings.output[index].follow) return;
        if (settings.virtuals)
            for (const auto &group : settings.groups)
                if (std::find(group.begin(), group.end(), index + 1) != group.end()) return;
        if (width == 2 && (settings.fourStateMask & (1U << index)))
        {
            auto &state = outputs[index];
            const bool enabled = value == 1 || value == 2;
            const bool blink = value == 2;
            if (!state.fourState || state.on != enabled || state.blink != blink)
            {
                state.on = enabled;
                state.fourState = true;
                state.blink = blink;
                state.started = false;
                state.phase = 0;
            }
        }
        else operate(index, on);
    }
    else if (address == settings.virtualAddress)
    {
        if (index >= 4)
        {
            if (on) start(index - 4, now, false);
            else stop(index - 4, true);
        }
        else if (settings.virtuals)
        {
            for (uint8_t member : settings.groups[index])
                if (member && member <= Outputs && !reserved(member - 1) && !settings.output[member - 1].follow)
                    operate(member - 1, on);
        }
    }
}

bool Engine::addressedCommand(const Settings &cfg, const uint8_t *p, size_t size)
{
    if (size < 2) return false;
    switch (p[0])
    {
    case Set:
        return size == 3 && isLocalAddress(cfg, p[1]);
    case Set4:
        return size == 4 && isLocalAddress(cfg, p[1]);
    case Set4M:
        if (size != 2 + 3U * p[1]) return false;
        for (size_t i = 2; i < size; i += 3)
            if (isLocalAddress(cfg, p[i])) return true;
        return false;
    case Prop:
        return size == 4 && p[2] < Outputs && isLocalAddress(cfg, p[1]) &&
            ((p[1] == cfg.physical && cfg.output[p[2]].pwm) ||
             (p[1] == cfg.virtualAddress && p[2] == 4 && cfg.virtuals && cfg.dim));
    default:
        return false;
    }
}

bool Engine::command(const uint8_t *p, size_t size, bool broadcast, uint32_t now)
{
    if (!active || size < 2) return false;
    if (broadcast)
    {
        if (p[0] == Start && size == 3 && p[1] == settings.virtualAddress && p[2] >= 4 && p[2] < 8)
            start(p[2] - 4, now, true);
        else if (p[0] == Stop && size == 2 && p[1])
        {
            for (unsigned i = 0; i < patterns.size(); ++i)
                if (settings.patterns[i].group == p[1]) stop(i, false);
        }
        else if (p[0] == Mirror && size == 3 && p[1] == settings.master && p[1] != settings.physical)
        {
            for (unsigned i = 0; i < Outputs; ++i)
                if (settings.output[i].follow) operate(i, p[2] & (1U << i));
        }
        else return false;
        return true;
    }
    const auto bits = [&](uint8_t address, unsigned value, unsigned width) {
        if (!isLocalAddress(settings, address)) return;
        for (unsigned i = 0; i < Outputs; ++i)
            set(address, i, (value >> (width * i)) & ((1U << width) - 1), width, now);
    };
    switch (p[0])
    {
    case Set:
        if (size != 3) return false;
        bits(p[1], p[2], 1);
        break;
    case Set4:
        if (size != 4) return false;
        bits(p[1], (unsigned(p[2]) << 8) | p[3], 2);
        break;
    case Set4M:
        if (size != 2 + 3U * p[1]) return false;
        for (unsigned i = 2; i < size; i += 3)
            bits(p[i], (unsigned(p[i + 1]) << 8) | p[i + 2], 2);
        break;
    case Prop:
        if (size != 4 || p[2] >= Outputs || !isLocalAddress(settings, p[1])) return false;
        if (p[1] == settings.physical && settings.output[p[2]].pwm)
            outputs[p[2]].remote = std::min<uint8_t>(100, p[3]);
        else if (p[1] == settings.virtualAddress && p[2] == 4 && settings.virtuals && settings.dim)
            globalDuty = std::min<uint8_t>(100, p[3]);
        break;
    default:
        return false;
    }
    return true;
}

void Engine::emit(uint8_t command, uint8_t address, uint8_t value)
{
    for (unsigned i = 0; i < count; ++i)
        if (messages[i].command == command && messages[i].address == address && messages[i].value == value)
            return;
    if (count < messages.size())
    {
        auto &message = messages[count++];
        message.command = command;
        message.address = address;
        message.value = value;
    }
}

bool Engine::pop(Packet &packet)
{
    if (!count) return false;
    packet = messages[0];
    std::move(messages.begin() + 1, messages.begin() + count--, messages.begin());
    return true;
}

void Engine::start(unsigned index, uint32_t now, bool chained)
{
    auto &state = patterns[index];
    const auto &cfg = settings.patterns[index];
    if (!cfg.mode || !cfg.members[0] || (state.phase && !(chained && state.phase == 3))) return;
    state.forward = cfg.mode != 2 && cfg.mode != 5;
    state.index = state.forward ? 0 : std::find(cfg.members.begin(), cfg.members.end(), 0) - cfg.members.begin() - 1;
    state.phase = 1;
    operate(cfg.members[state.index] - 1, true);
    state.deadline = now + 10U * std::max<uint8_t>(cfg.onTime, 1);
}

void Engine::stop(unsigned index, bool propagate)
{
    auto &state = patterns[index];
    const auto &cfg = settings.patterns[index];
    if (!state.phase) return;
    if (state.phase == 1) operate(cfg.members[state.index] - 1, false);
    state.phase = 0;
    if (propagate && cfg.group) emit(Stop, cfg.group);
}

void Engine::advance(unsigned index, uint32_t now)
{
    auto &state = patterns[index];
    const auto &cfg = settings.patterns[index];
    if (!state.phase || state.phase == 3 || !reached(now, state.deadline)) return;
    if (state.phase == 1)
    {
        operate(cfg.members[state.index] - 1, false);
        state.phase = 2;
        state.deadline = now + 10U * std::max<uint8_t>(cfg.offTime, 1);
        return;
    }
    const unsigned length = std::find(cfg.members.begin(), cfg.members.end(), 0) - cfg.members.begin();
    const bool single = cfg.mode >= 4;
    const bool bounce = cfg.mode == 3 || cfg.mode == 6;
    bool done = length == 1 && single;
    if (length > 1)
    {
        if (state.forward && state.index + 1U < length) ++state.index;
        else if (!state.forward && state.index) --state.index;
        else if (state.forward && bounce) { state.forward = false; --state.index; }
        else if (single) done = true;
        else if (bounce) { state.forward = true; ++state.index; }
        else state.index = state.forward ? 0 : length - 1;
    }
    if (done)
    {
        state.phase = 3;
        if (cfg.next != settings.physical && cfg.next != settings.virtualAddress)
            emit(Start, cfg.next, index + 4);
        return;
    }
    state.phase = 1;
    operate(cfg.members[state.index] - 1, true);
    state.deadline = now + 10U * std::max<uint8_t>(cfg.onTime, 1);
}

bool Engine::morse(OutputState &state, uint32_t now)
{
    if (!state.started)
    {
        state.started = true;
        state.letter = state.symbol = state.phase = 0;
        state.deadline = now;
    }
    if (!reached(now, state.deadline)) return state.phase == 1;
    const auto wait = [&](uint8_t periods) { state.deadline = now + 100U * std::max<uint8_t>(periods, 1); };
    if (state.phase == 1)
    {
        const char *code = morseCode(text[state.letter]);
        if (code[++state.symbol]) wait(settings.gap);
        else
        {
            ++state.letter;
            state.symbol = 0;
            if (text[state.letter] == ' ')
            {
                while (text[state.letter] == ' ') ++state.letter;
                wait(settings.wordGap);
            }
            else wait(settings.letterGap);
        }
        state.phase = 0;
        return false;
    }
    while (text[state.letter] && !*morseCode(text[state.letter])) ++state.letter;
    if (!text[state.letter])
    {
        state.on = false;
        return false;
    }
    state.phase = 1;
    wait(morseCode(text[state.letter])[state.symbol] == '-' ? settings.dah : settings.dit);
    return true;
}

uint8_t Engine::level(unsigned index, uint32_t now)
{
    const auto &cfg = settings.output[index];
    auto &state = outputs[index];
    if (cfg.pwm == 2 && !state.fourState) return state.remote;
    if (!state.on) return 0;
    const uint8_t high = cfg.pwm == 3 ? state.remote * globalDuty / 100 : cfg.pwm ? state.remote : 100;
    const uint8_t effect = state.fourState ? (state.blink ? 1 : 0) : cfg.effect;
    if (effect == 1)
    {
        if (!state.started) { state.started = true; state.start = now; }
        const unsigned on = 50U * std::max<uint8_t>(cfg.onTime, 1);
        const unsigned burst = on * (2U * std::max<uint8_t>(cfg.flashes, 1) - 1);
        const unsigned elapsed = (now - state.start) % (burst + 50U * std::max<uint8_t>(cfg.offTime, 1));
        return elapsed < burst && (elapsed / on) % 2 == 0 ? high : 0;
    }
    return effect == 2 && !morse(state, now) ? 0 : high;
}

void Engine::tick(uint32_t now, bool connected, uint8_t enabled)
{
    if (!connected)
    {
        if (active && settings.failsafe)
        {
            outputs = {};
            for (unsigned i = 0; i < Outputs; ++i)
                outputs[i].remote = settings.output[i].pwm != 2 || (settings.failsafe == 2 && (settings.failsafeMask & (1U << i))) ?
                    settings.output[i].duty : 0;
            patterns = {};
            globalDuty = 100;
        }
        active = published = false;
        count = 0;
        if (settings.failsafe)
            for (unsigned i = 0; i < Outputs; ++i)
                levels[i] = settings.failsafe == 2 && (enabled & settings.failsafeMask & (1U << i)) ?
                    (settings.output[i].pwm ? settings.output[i].duty : 100) : 0;
        return;
    }
    active = true;
    for (unsigned i = 0; i < patterns.size(); ++i) advance(i, now);
    uint8_t mask = 0;
    for (unsigned i = 0; i < Outputs; ++i)
    {
        levels[i] = enabled & (1U << i) ? level(i, now) : 0;
        if (levels[i]) mask |= 1U << i;
    }
    if (settings.publish && (!published || mask != lastMask)) emit(Mirror, settings.physical, mask);
    published = settings.publish;
    lastMask = mask;
}
}
