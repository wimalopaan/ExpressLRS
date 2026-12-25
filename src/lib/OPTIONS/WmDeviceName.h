#pragma once

#include <stddef.h>
#include <string.h>

namespace WmDeviceName
{
template <size_t Capacity, size_t SuffixSize>
void setWithSuffix(char (&destination)[Capacity], const char *base, const char (&suffix)[SuffixSize])
{
    static_assert(SuffixSize <= Capacity, "Device name suffix does not fit");
    const size_t maxBaseLength = Capacity - SuffixSize;
    size_t length = strlen(base);
    if (length > maxBaseLength)
    {
        length = maxBaseLength;
        while (length > 0 && (static_cast<unsigned char>(base[length]) & 0xC0) == 0x80)
            --length;
    }
    memmove(destination, base, length);
    memcpy(destination + length, suffix, SuffixSize);
}
}
