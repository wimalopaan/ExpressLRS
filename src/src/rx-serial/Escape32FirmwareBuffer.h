#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

struct FirmwareBuffer {
    static constexpr size_t MaxSize = 64 * 1024;
    inline explicit FirmwareBuffer(const size_t size) : size{size}{
        data = new uint8_t[size];
    }
    ~FirmwareBuffer() {
        delete[] data;
    }
    FirmwareBuffer(const FirmwareBuffer&) = delete;
    FirmwareBuffer& operator=(const FirmwareBuffer&) = delete;
    const size_t size = 0;
    std::array<char, 64> name{};
    uint8_t* data = nullptr;
    uint32_t length{};
    bool isBootloader = false;
};

extern FirmwareBuffer* firmwareBuffer;
