#pragma once

#include <atomic>
#include <cstdint>

class WmRxWebSocketFailure
{
public:
    void mark(uint32_t generation)
    {
        uint32_t previous = failed.load();
        while (int32_t(generation - previous) > 0 &&
               !failed.compare_exchange_weak(previous, generation))
        {
        }
    }

    bool affects(uint32_t generation) const { return failed.load() == generation; }
    void reset() { failed.store(0); }

private:
    std::atomic<uint32_t> failed{0};
};
