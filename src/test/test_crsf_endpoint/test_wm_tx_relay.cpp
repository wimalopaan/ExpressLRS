#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRELAY 1

#include "unity.h"
#include "../../lib/Handset/WmTxRelay.cpp"

void wmTxRelayMapsCopiesAndPreservesCrc()
{
    GENERIC_CRC8 crc(CRSF_CRC_POLY);
    CRSFAddressMapper mapper;
    uint8_t original[] = {CRSF_ADDRESS_CRSF_TRANSMITTER, 5, CRSF_FRAMETYPE_DEVICE_INFO,
                          CRSF_ADDRESS_CRSF_RECEIVER, CRSF_ADDRESS_CRSF_TRANSMITTER, 42, 0};
    original[6] = crc.calc(&original[2], 4);
    uint8_t saved[sizeof(original)];
    memcpy(saved, original, sizeof(original));
    uint8_t mapped[CRSF_MAX_PACKET_LEN] = {};

    const auto *out = WmTxRelay::mapOutgoing((const crsf_header_t *)original, sizeof(original),
                                             mapped, &mapper, crc);
    TEST_ASSERT_EQUAL_PTR(mapped, out);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(saved, original, sizeof(original));
    TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_CRSF_REPEATER_RECEIVER, mapped[3]);
    TEST_ASSERT_EQUAL_UINT8(CRSF_ADDRESS_CRSF_REPEATER_TRANSMITTER, mapped[4]);
    TEST_ASSERT_EQUAL_UINT8(crc.calc(&mapped[2], 4), mapped[6]);

    WmTxRelay::mapIncoming(mapped, &mapper, crc);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(saved, mapped, sizeof(original));

    WmTxRelay::mapIncoming(original, nullptr, crc);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(saved, original, sizeof(original));
    TEST_ASSERT_EQUAL_PTR(original, WmTxRelay::mapOutgoing((const crsf_header_t *)original,
                                                           sizeof(original), mapped, nullptr, crc));
    original[2] = CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
    TEST_ASSERT_EQUAL_PTR(original, WmTxRelay::mapOutgoing((const crsf_header_t *)original,
                                                           sizeof(original), mapped, &mapper, crc));
    memcpy(saved, original, sizeof(original));
    WmTxRelay::mapIncoming(original, &mapper, crc);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(saved, original, sizeof(original));
}
