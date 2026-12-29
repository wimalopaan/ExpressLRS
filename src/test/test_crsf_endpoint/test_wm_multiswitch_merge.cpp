#include <cstring>
#include <vector>

#include "unity.h"
#include "crc.h"
#include "../../lib/ADC/WmMultiSwitchMerge.h"

namespace
{
using Merge = WmMultiSwitchMerge;

std::vector<uint8_t> frame(std::initializer_list<uint8_t> payload, bool inner = false)
{
    std::vector<uint8_t> bytes = {0xc8, 0, CRSF_FRAMETYPE_COMMAND, 0, 0xea};
    bytes.insert(bytes.end(), payload);
    if (inner) bytes.push_back(crsfCommandCrc(bytes.data() + 2, bytes.size() - 2));
    bytes.push_back(0);
    bytes[1] = bytes.size() - 2;
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    bytes.back() = crc.calc(bytes.data() + 2, bytes.size() - 3);
    return bytes;
}

void checkCrc(const uint8_t *bytes, size_t size, bool inner)
{
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    TEST_ASSERT_EQUAL_HEX8(crc.calc(bytes + 2, size - 3), bytes[size - 1]);
    if (inner)
        TEST_ASSERT_EQUAL_HEX8(crsfCommandCrc(bytes + 2, size - 4), bytes[size - 2]);
}
}

void wmMergeSetAndLocalUpdates()
{
    Merge merge;
    TEST_ASSERT_FALSE(merge.configure(240, 1));
    TEST_ASSERT_FALSE(merge.configure(240, 0));
    TEST_ASSERT_TRUE(merge.configure(240, 0x0033));
    TEST_ASSERT_FALSE(merge.configure(240, 3));
    uint16_t word = 0xffff;
    TEST_ASSERT_TRUE(merge.combined(240, word));
    TEST_ASSERT_EQUAL_HEX16(0, word);
    TEST_ASSERT_FALSE(merge.combined(241, word));
    TEST_ASSERT_FALSE(merge.updateLocal(241, 1));
    TEST_ASSERT_TRUE(merge.updateLocal(240, 0x0022));
    TEST_ASSERT_TRUE(merge.combined(240, word));
    TEST_ASSERT_EQUAL_HEX16(0x0022, word);

    for (bool inner : {false, true})
    {
        const auto input = frame({0xa1, 1, 240, 0x87}, inner);
        const auto original = input;
        uint8_t output[64]{};
        size_t length = 0;
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                              int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
        TEST_ASSERT_EQUAL_UINT(input.size() + 1, length);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(original.data(), input.data(), input.size());
        TEST_ASSERT_EQUAL_HEX8(7, output[6]);
        TEST_ASSERT_EQUAL_HEX8(240, output[7]);
        // Binary 0x87 expands to 0x4015; local slots 0 and 2 win.
        TEST_ASSERT_EQUAL_HEX8(0x40, output[8]);
        TEST_ASSERT_EQUAL_HEX8(0x26, output[9]);
        checkCrc(output, length, inner);
        TEST_ASSERT_TRUE(merge.combined(240, word));
        TEST_ASSERT_EQUAL_HEX16(0x4026, word);
    }
    TEST_ASSERT_TRUE(merge.updateLocal(240, 0x0031));
    TEST_ASSERT_TRUE(merge.combined(240, word));
    TEST_ASSERT_EQUAL_HEX16(0x4035, word);
}

void wmMergeSet4mPreservesUnrelatedGroups()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(5, 0x0003));
    TEST_ASSERT_TRUE(merge.configure(9, 0xc000));
    TEST_ASSERT_TRUE(merge.updateLocal(5, 2));
    TEST_ASSERT_TRUE(merge.updateLocal(9, 0xc000));
    auto input = frame({0xa1, 9, 3, 5, 0x12, 0x35, 7, 0x55, 0xaa, 9, 0x81, 0x23}, true);
    uint8_t output[64]{};
    size_t length = 0;
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
    TEST_ASSERT_EQUAL_UINT(input.size(), length);
    const uint8_t expected[] = {5, 0x12, 0x36, 7, 0x55, 0xaa, 9, 0xc1, 0x23};
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, output + 8, sizeof(expected));
    checkCrc(output, length, true);
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(0x1236, word);
    TEST_ASSERT_TRUE(merge.combined(9, word));
    TEST_ASSERT_EQUAL_HEX16(0xc123, word);

    auto single = frame({0xa1, 7, 5, 0xab, 0xcd});
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(single.data(), single.size(), output, sizeof(output), length)));
    TEST_ASSERT_EQUAL_HEX8(0xab, output[8]);
    TEST_ASSERT_EQUAL_HEX8(0xce, output[9]);
    checkCrc(output, length, false);
}

void wmMergeInvalidAndUnsupportedFramesAreUntouched()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(5, 3));
    TEST_ASSERT_TRUE(merge.updateLocal(5, 2));
    uint8_t output[64];
    std::memset(output, 0xa5, sizeof(output));
    size_t length = 42;
    auto valid = frame({0xa1, 7, 5, 0x12, 0x34}, true);
    auto badOuter = valid;
    badOuter.back() ^= 1;
    auto badInner = valid;
    badInner[badInner.size() - 2] ^= 1;
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    badInner.back() = crc.calc(badInner.data() + 2, badInner.size() - 3);
    auto malformed = frame({0xa1, 9, 2, 5, 0x12, 0x34}, false);
    auto unknown = frame({0xa1, 7, 6, 0x12, 0x34});
    auto unsupported = frame({0xa1, 8, 5, 0x12, 0x34});
    auto nonswitch = frame({0xa0, 7, 5, 0x12, 0x34});
    for (const auto *bytes : {&badOuter, &badInner, &malformed, &unknown, &unsupported, &nonswitch})
    {
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::PassThrough),
                              int(merge.transform(bytes->data(), bytes->size(), output, sizeof(output), length)));
        TEST_ASSERT_EQUAL_UINT(0, length);
        TEST_ASSERT_EQUAL_HEX8(0xa5, output[0]);
    }
    for (size_t size = 0; size < valid.size(); ++size)
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::PassThrough),
                              int(merge.transform(valid.data(), size, output, sizeof(output), length)));
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::NoSpace),
                          int(merge.transform(valid.data(), valid.size(), output, valid.size() - 1, length)));
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::NoSpace),
                          int(merge.transform(valid.data(), valid.size(), valid.data(), valid.size(), length)));
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(2, word);
}

void wmMergeConfigurationBounds()
{
    Merge merge;
    for (unsigned i = 0; i < Merge::MaxGroups; ++i)
        TEST_ASSERT_TRUE(merge.configure(i, 3));
    TEST_ASSERT_FALSE(merge.configure(255, 3));
}

void wmMergeMaximumFrameAndRepeatedAddress()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(5, 3));
    TEST_ASSERT_TRUE(merge.updateLocal(5, 3));
    std::vector<uint8_t> bytes = {0xc8, 62, CRSF_FRAMETYPE_COMMAND, 0, 0xea, 0xa1, 9, 18};
    for (unsigned i = 0; i < 18; ++i)
    {
        bytes.push_back(i == 0 || i == 17 ? 5 : 200 + i);
        bytes.push_back(i);
        bytes.push_back(i << 2);
    }
    bytes.push_back(crsfCommandCrc(bytes.data() + 2, bytes.size() - 2));
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    bytes.push_back(crc.calc(bytes.data() + 2, bytes.size() - 2));
    TEST_ASSERT_EQUAL_UINT(CRSF_MAX_PACKET_LEN, bytes.size());
    uint8_t output[64]{};
    size_t length = 0;
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(bytes.data(), bytes.size(), output, sizeof(output), length)));
    TEST_ASSERT_EQUAL_UINT(64, length);
    TEST_ASSERT_EQUAL_HEX8(3, output[10]);
    TEST_ASSERT_EQUAL_HEX8(0x47, output[61]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(bytes.data() + 11, output + 11, 48);
    checkCrc(output, length, true);
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(0x1147, word);
}

void wmMergeClearRemotePreservesLocalAndAcceptsNewData()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(5, 0x0003));
    TEST_ASSERT_TRUE(merge.configure(9, 0xc000));
    TEST_ASSERT_TRUE(merge.updateLocal(5, 2));
    TEST_ASSERT_TRUE(merge.updateLocal(9, 0x8000));
    auto input = frame({0xa1, 9, 2, 5, 0xff, 0xff, 9, 0xff, 0xff});
    uint8_t output[64]{};
    size_t length;
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
    merge.clearRemote();
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(2, word);
    TEST_ASSERT_TRUE(merge.combined(9, word));
    TEST_ASSERT_EQUAL_HEX16(0x8000, word);
    auto next = frame({0xa1, 7, 5, 0x12, 0x34});
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(next.data(), next.size(), output, sizeof(output), length)));
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(0x1236, word);
    TEST_ASSERT_TRUE(merge.combined(9, word));
    TEST_ASSERT_EQUAL_HEX16(0x8000, word);
}

void wmMergeClearsRemoteOnDisconnectAndReconnect()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(5, 3));
    TEST_ASSERT_TRUE(merge.updateLocal(5, 2));
    const auto input = frame({0xa1, 7, 5, 0xff, 0xff});
    uint8_t output[64]{};
    size_t length;
    merge.syncRemote(true, 1);
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
        int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(0xfffe, word);
    merge.syncRemote(false, 1);
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(2, word);
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
        int(merge.transform(input.data(), input.size(), output, sizeof(output), length, false)));
    TEST_ASSERT_EQUAL_HEX8(0, output[8]);
    TEST_ASSERT_EQUAL_HEX8(2, output[9]);
    merge.syncRemote(true, 2);
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(2, word);
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
        int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
    merge.syncRemote(true, 3);
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(2, word);
}

void wmMergeSet64PagesAndCrc()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(243, 0x0030));
    TEST_ASSERT_TRUE(merge.updateLocal(243, 0x0020));
    uint8_t output[64]{};
    size_t length;
    for (bool inner : {false, true})
    {
        const auto input = frame({0xa1, 8, 240, 0xb3, 0xab, 0xcd}, inner);
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                              int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
        TEST_ASSERT_EQUAL_UINT(input.size(), length);
        TEST_ASSERT_EQUAL_HEX8(0xb3, output[8]);
        TEST_ASSERT_EQUAL_HEX8(0xab, output[9]);
        TEST_ASSERT_EQUAL_HEX8(0xed, output[10]);
        checkCrc(output, length, inner);
    }
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(243, word));
    TEST_ASSERT_EQUAL_HEX16(0xabed, word);
    auto otherPage = frame({0xa1, 8, 240, 4, 0, 0});
    auto invalidBase = frame({0xa1, 8, 239, 3, 0, 0});
    auto invalidCrc = frame({0xa1, 8, 240, 3, 0, 0}, true);
    invalidCrc[invalidCrc.size() - 2] ^= 1;
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    invalidCrc.back() = crc.calc(invalidCrc.data() + 2, invalidCrc.size() - 3);
    for (const auto *input : {&otherPage, &invalidBase, &invalidCrc})
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::PassThrough),
                              int(merge.transform(input->data(), input->size(), output, sizeof(output), length)));
    TEST_ASSERT_TRUE(merge.combined(243, word));
    TEST_ASSERT_EQUAL_HEX16(0xabed, word);
}

void wmMergeChecksOriginAndDestination()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(5, 3));
    TEST_ASSERT_TRUE(merge.updateLocal(5, 2));
    uint8_t output[64];
    size_t length;
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    for (bool inner : {false, true})
    {
        for (unsigned destination : {0U, 0xc0U, 0xcfU, 0xecU})
        {
            auto input = frame({0xa1, 7, 5, 0x12, 0x34}, inner);
            input[3] = destination;
            if (inner) input[input.size() - 2] = crsfCommandCrc(input.data() + 2, input.size() - 4);
            input.back() = crc.calc(input.data() + 2, input.size() - 3);
            TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                                  int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
            checkCrc(output, length, inner);
        }
        for (unsigned destination : {1U, 0xbfU, 0xd0U, 0xeaU, 0xedU, 0xffU})
        {
            auto input = frame({0xa1, 7, 5, 0xff, 0xff}, inner);
            input[3] = destination;
            if (inner) input[input.size() - 2] = crsfCommandCrc(input.data() + 2, input.size() - 4);
            input.back() = crc.calc(input.data() + 2, input.size() - 3);
            const auto original = input;
            std::memset(output, 0xa5, sizeof(output));
            TEST_ASSERT_EQUAL_INT(int(Merge::Result::PassThrough),
                                  int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
            TEST_ASSERT_EQUAL_UINT(0, length);
            TEST_ASSERT_EQUAL_HEX8(0xa5, output[0]);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(original.data(), input.data(), input.size());
        }
        for (unsigned origin : {0U, 0xc8U, 0xecU, 0xebU, 0xffU})
        {
            auto input = frame({0xa1, 7, 5, 0xff, 0xff}, inner);
            input[4] = origin;
            if (inner) input[input.size() - 2] = crsfCommandCrc(input.data() + 2, input.size() - 4);
            input.back() = crc.calc(input.data() + 2, input.size() - 3);
            TEST_ASSERT_EQUAL_INT(int(Merge::Result::PassThrough),
                                  int(merge.transform(input.data(), input.size(), output, sizeof(output), length)));
        }
    }
    uint16_t word;
    TEST_ASSERT_TRUE(merge.combined(5, word));
    TEST_ASSERT_EQUAL_HEX16(0x1236, word);
}

void wmMergeInvalidRemoteDoesNotCache()
{
    Merge merge;
    TEST_ASSERT_TRUE(merge.configure(243, 3));
    TEST_ASSERT_TRUE(merge.configure(244, 0x30));
    TEST_ASSERT_TRUE(merge.updateLocal(243, 2));
    TEST_ASSERT_TRUE(merge.updateLocal(244, 0x20));
    uint8_t output[64];
    size_t length;
    auto prior = frame({0xa1, 7, 243, 0x12, 0x34});
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(prior.data(), prior.size(), output, sizeof(output), length)));
    uint16_t word;
    for (bool inner : {false, true})
    {
        auto set = frame({0xa1, 1, 243, 0xff}, inner);
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                              int(merge.transform(set.data(), set.size(), output, sizeof(output), length, false)));
        TEST_ASSERT_EQUAL_HEX8(7, output[6]);
        TEST_ASSERT_EQUAL_HEX8(0, output[8]);
        TEST_ASSERT_EQUAL_HEX8(2, output[9]);
        checkCrc(output, length, inner);
        auto set4 = frame({0xa1, 7, 243, 0xff, 0xff}, inner);
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                              int(merge.transform(set4.data(), set4.size(), output, sizeof(output), length, false)));
        TEST_ASSERT_EQUAL_HEX8(0, output[8]);
        TEST_ASSERT_EQUAL_HEX8(2, output[9]);
        checkCrc(output, length, inner);
        auto set64 = frame({0xa1, 8, 240, 0xa3, 0xff, 0xff}, inner);
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                              int(merge.transform(set64.data(), set64.size(), output, sizeof(output), length, false)));
        TEST_ASSERT_EQUAL_HEX8(0xa3, output[8]);
        TEST_ASSERT_EQUAL_HEX8(0, output[9]);
        TEST_ASSERT_EQUAL_HEX8(2, output[10]);
        checkCrc(output, length, inner);
        auto set4m = frame({0xa1, 9, 3, 243, 0xff, 0xff, 244, 0xff, 0xff, 245, 0xaa, 0xbb}, inner);
        TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                              int(merge.transform(set4m.data(), set4m.size(), output, sizeof(output), length, false)));
        const uint8_t expected[] = {243, 0, 2, 244, 0, 0x20, 245, 0xaa, 0xbb};
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, output + 8, sizeof(expected));
        checkCrc(output, length, inner);
    }
    TEST_ASSERT_TRUE(merge.combined(243, word));
    TEST_ASSERT_EQUAL_HEX16(0x1236, word);
    TEST_ASSERT_TRUE(merge.combined(244, word));
    TEST_ASSERT_EQUAL_HEX16(0x0020, word);
    merge.clearRemote();
    TEST_ASSERT_TRUE(merge.combined(243, word));
    TEST_ASSERT_EQUAL_HEX16(2, word);
    auto next = frame({0xa1, 7, 243, 0x45, 0x67});
    TEST_ASSERT_EQUAL_INT(int(Merge::Result::Rewritten),
                          int(merge.transform(next.data(), next.size(), output, sizeof(output), length)));
    TEST_ASSERT_TRUE(merge.combined(243, word));
    TEST_ASSERT_EQUAL_HEX16(0x4566, word);
}
