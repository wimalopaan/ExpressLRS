#pragma once

#include <stdint.h>

namespace WmRxBridgeLed
{
enum class State : uint8_t
{
    Normal,
    Waiting,
    Active
};

inline State select(bool disconnected, bool binding, bool wifi, bool paired, bool active)
{
    if (!disconnected || binding || wifi || !paired)
        return State::Normal;
    return active ? State::Active : State::Waiting;
}

inline bool ledOn(State state, uint32_t now)
{
    return state == State::Active || (state == State::Waiting && now % 1000 < 100);
}
}
