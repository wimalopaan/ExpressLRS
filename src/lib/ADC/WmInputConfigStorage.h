#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace WmInputConfig
{
template<typename Filesystem, typename Text>
const char *writeLayoutAtomically(Filesystem &fs, const Text &output)
{
    constexpr const char *temporary = "/wm-inputs.tmp";
    auto file = fs.open(temporary, "w");
    if (!file)
        return "Cannot open temp file";
    const size_t written = file.write((const uint8_t *)output.c_str(), output.length());
    file.flush();
    file.close();
    if (written != output.length())
    {
        fs.remove(temporary);
        return "Cannot write layout";
    }
    file = fs.open(temporary, "r");
    bool verified = file && file.size() == output.length();
    uint8_t buffer[128];
    size_t offset = 0;
    while (verified && offset < output.length())
    {
        const size_t remaining = output.length() - offset;
        const size_t requested = remaining < sizeof(buffer) ? remaining : sizeof(buffer);
        const auto count = file.read(buffer, requested);
        if (count <= 0 || size_t(count) > requested ||
            memcmp(buffer, output.c_str() + offset, count) != 0)
            verified = false;
        else
            offset += count;
    }
    if (file)
        file.close();
    if (!verified || !fs.rename(temporary, "/hardware.json"))
    {
        fs.remove(temporary);
        return "Cannot save layout";
    }
    return nullptr;
}
}
