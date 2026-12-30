#pragma once

#include <stdint.h>

namespace LbtPendingTx
{
struct State
{
    uint32_t started = 0;
    uint32_t duration = 0;
    bool pending = false;
};

inline __attribute__((always_inline)) void start(State &state, uint32_t now, uint32_t duration)
{
    state.started = now;
    state.duration = duration;
    state.pending = true;
}

inline __attribute__((always_inline)) bool take(State &state, uint32_t now, bool force)
{
    if (!state.pending || (!force && uint32_t(now - state.started) < state.duration))
        return false;
    state.pending = false;
    return true;
}
}
