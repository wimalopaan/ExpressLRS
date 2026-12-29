#pragma once

#include "WmMultiSwitch.h"
#include <algorithm>
#include <type_traits>

namespace WmMultiSwitch
{
namespace Storage
{
constexpr uint32_t LegacyMagic = 0x574d5301;
constexpr uint32_t Magic = 0x574d5302;
constexpr size_t LegacySize = offsetof(Settings, fourStateMask);
static_assert(sizeof(Settings) == LegacySize + 1, "Multiswitch legacy layout changed");
static_assert(std::is_trivially_copyable<Settings>::value, "Multiswitch settings must be byte-copyable");

struct LegacyRecord
{
    uint32_t magic;
    uint8_t settings[LegacySize];
    uint32_t checksum;
};

struct Record
{
    uint32_t magic;
    Settings settings;
    uint32_t checksum;
};

inline uint32_t checksum(const void *data, size_t size)
{
    uint32_t hash = 2166136261U;
    const auto *bytes = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < size; ++i) hash = (hash ^ bytes[i]) * 16777619U;
    return hash;
}

template<typename Eeprom>
bool load(Eeprom &storage, unsigned offset, Settings &settings)
{
    uint32_t magic;
    storage.Get(offset, magic);
    if (magic == Magic)
    {
        Record record{};
        storage.Get(offset, record);
        if (record.checksum != checksum(&record.settings, sizeof(record.settings)))
            return false;
        settings = record.settings;
        return true;
    }
    if (magic == LegacyMagic)
    {
        LegacyRecord record{};
        storage.Get(offset, record);
        if (record.checksum != checksum(record.settings, sizeof(record.settings)))
            return false;
        Settings migrated{};
        std::copy(record.settings, record.settings + LegacySize, reinterpret_cast<uint8_t *>(&migrated));
        settings = migrated;
        return true;
    }
    return false;
}

inline Record makeRecord(const Settings &settings)
{
    return {Magic, settings, checksum(&settings, sizeof(settings))};
}
}
}
