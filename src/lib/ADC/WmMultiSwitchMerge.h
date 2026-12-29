#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "crsf_protocol.h"

// Configure groups before concurrent use. Synchronize syncRemote with transform;
// individual group updates and reads use atomic snapshots.
class WmMultiSwitchMerge
{
public:
    static constexpr size_t MaxGroups = 16;
    enum class Result { PassThrough, Rewritten, NoSpace };

    // Each occupied output must have both bits set. Duplicate addresses fail.
    bool configure(uint8_t address, uint16_t occupied)
    {
        if (!occupied || count == MaxGroups || find(address) != MaxGroups)
            return false;
        for (unsigned i = 0; i < 8; ++i)
            if (((occupied >> (2 * i)) & 3U) != 0 &&
                ((occupied >> (2 * i)) & 3U) != 3)
                return false;
        groups[count].address = address;
        groups[count].occupied = occupied;
        groups[count].state.store(0);
        ++count;
        return true;
    }

    bool updateLocal(uint8_t address, uint16_t word)
    {
        const size_t index = find(address);
        if (index == MaxGroups) return false;
        replace(groups[index], word, true);
        return true;
    }

    bool combined(uint8_t address, uint16_t &word) const
    {
        const size_t index = find(address);
        if (index == MaxGroups) return false;
        const Group &group = groups[index];
        word = overlay(group, group.state.load());
        return true;
    }

    // Clears each group atomically while retaining its local word. To guarantee
    // all groups stay cleared after a loss, the caller must quiesce ingress.
    void clearRemote()
    {
        for (size_t i = 0; i < count; ++i)
            replace(groups[i], 0, false);
    }

    void syncRemote(bool valid, uint32_t generation)
    {
        if (!valid || generation != remoteGeneration)
        {
            clearRemote();
            remoteGeneration = generation;
        }
    }

    // PassThrough means forward the original input; output is only populated on
    // Rewritten. NoSpace also leaves state untouched. Input and output must not
    // overlap; inputLength must be exactly one complete frame. When remoteValid
    // is false, matched groups use zero remote bits without changing the cache.
    // Call clearRemote on loss to also clear cached state returned by combined().
    Result transform(const uint8_t *input, size_t inputLength,
                     uint8_t *output, size_t capacity, size_t &outputLength,
                     bool remoteValid = true)
    {
        outputLength = 0;
        if (!input || inputLength < 6 || inputLength > CRSF_MAX_PACKET_LEN ||
            size_t(input[1]) + 2 != inputLength || input[2] != CRSF_FRAMETYPE_COMMAND ||
            input[4] != CRSF_ADDRESS_RADIO_TRANSMITTER ||
            (input[3] != CRSF_ADDRESS_BROADCAST && input[3] != CRSF_ADDRESS_CRSF_RECEIVER &&
             (input[3] < 0xc0 || input[3] > 0xcf)) ||
            crc(input + 2, inputLength - 3, CRSF_CRC_POLY) != input[inputLength - 1] ||
            inputLength < 8 || input[5] != CRSF_COMMAND_SWITCH)
            return Result::PassThrough;

        constexpr uint8_t Set = 1, Set4 = 7, Set64 = 8, Set4M = 9;
        const uint8_t command = input[6];
        const size_t payloadLength = inputLength - 6;
        size_t expected, groupOffset, groupCount;
        if (command == Set || command == Set4)
        {
            expected = command == Set ? 4 : 5;
            groupOffset = 7;
            groupCount = 1;
        }
        else if (command == Set4M && payloadLength >= 3)
        {
            groupCount = input[7];
            expected = 3 + 3 * groupCount;
            groupOffset = 8;
        }
        else if (command == Set64 && payloadLength >= 6 && input[7] == 240)
        {
            expected = 6;
            groupOffset = 8;
            groupCount = 1;
        }
        else return Result::PassThrough;

        const bool inner = payloadLength == expected + 1;
        if (payloadLength != expected && !inner) return Result::PassThrough;
        if (inner && crsfCommandCrc(input + 2, inputLength - 4) != input[inputLength - 2])
            return Result::PassThrough;

        bool matches = false;
        for (size_t i = 0; i < groupCount; ++i)
        {
            const uint8_t address = command == Set64 ? 240 + (input[8] & 7U) :
                                                      input[groupOffset + i * 3];
            matches |= find(address) != MaxGroups;
        }
        if (!matches) return Result::PassThrough;

        const size_t newLength = inputLength + (command == Set ? 1 : 0);
        const uintptr_t inAddress = reinterpret_cast<uintptr_t>(input);
        const uintptr_t outAddress = reinterpret_cast<uintptr_t>(output);
        if (!output || capacity < newLength || newLength > CRSF_MAX_PACKET_LEN ||
            (outAddress >= inAddress ? outAddress - inAddress < inputLength :
                                       inAddress - outAddress < newLength))
            return Result::NoSpace;

        uint8_t frame[CRSF_MAX_PACKET_LEN];
        std::memcpy(frame, input, inputLength);
        if (command == Set)
        {
            frame[1]++;
            frame[6] = Set4;
        }
        for (size_t i = 0; i < groupCount; ++i)
        {
            const size_t offset = groupOffset + i * 3;
            const uint8_t address = command == Set64 ? 240 + (input[8] & 7U) : input[offset];
            const size_t index = find(address);
            if (index == MaxGroups) continue;
            uint16_t remote = 0;
            if (command == Set)
            {
                for (unsigned bit = 0; bit < 8; ++bit)
                    remote |= uint16_t((input[offset + 1] >> bit) & 1U) << (2 * bit);
            }
            else remote = (uint16_t(input[offset + 1]) << 8) | input[offset + 2];
            const uint32_t state = remoteValid ? replace(groups[index], remote, false) :
                                                 (groups[index].state.load() & 0xffff0000U);
            const uint16_t merged = overlay(groups[index], state);
            frame[offset + 1] = merged >> 8;
            frame[offset + 2] = merged;
        }
        if (inner)
            frame[newLength - 2] = crsfCommandCrc(frame + 2, newLength - 4);
        frame[newLength - 1] = crc(frame + 2, newLength - 3, CRSF_CRC_POLY);
        std::memcpy(output, frame, newLength);
        outputLength = newLength;
        return Result::Rewritten;
    }

private:
    struct Group
    {
        uint8_t address = 0;
        uint16_t occupied = 0;
        // High half is local, low half remote.
        std::atomic<uint32_t> state{0};
    };
    Group groups[MaxGroups];
    size_t count = 0;
    uint32_t remoteGeneration = 0;

    size_t find(uint8_t address) const
    {
        for (size_t i = 0; i < count; ++i)
            if (groups[i].address == address) return i;
        return MaxGroups;
    }
    static uint16_t overlay(const Group &group, uint32_t state)
    {
        return (uint16_t(state >> 16) & group.occupied) |
               (uint16_t(state) & uint16_t(~group.occupied));
    }
    static uint32_t replace(Group &group, uint16_t word, bool local)
    {
        uint32_t old = group.state.load(), updated;
        do {
            updated = local ? ((old & 0xffffU) | (uint32_t(word) << 16)) :
                              ((old & 0xffff0000U) | word);
        } while (!group.state.compare_exchange_weak(old, updated));
        return updated;
    }
    static uint8_t crc(const uint8_t *data, size_t size, uint8_t poly)
    {
        uint8_t value = 0;
        while (size--)
        {
            value ^= *data++;
            for (unsigned bit = 0; bit < 8; ++bit)
                value = (value << 1) ^ ((value & 0x80) ? poly : 0);
        }
        return value;
    }
};
