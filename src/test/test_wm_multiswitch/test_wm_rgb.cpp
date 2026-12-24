#define WMEXTENSION 1
#define WMSUMDV3_SWITCH 1
#define WMRGBLED_SWITCH 1
#define HAS_WM_MULTISWITCH 1
#define TARGET_RX 1

#include "unity.h"
#include "../../lib/rx-crsf/RXEndpoint.h"
#include "../../lib/LED/WmRgb.cpp"

#include <vector>

RXEndpoint::RXEndpoint() : RxTxEndpoint(CRSF_ADDRESS_CRSF_RECEIVER) {}
bool RXEndpoint::handleRaw(const CRSFConnector *, const crsf_header_t *) { return false; }
void RXEndpoint::handleMessage(const crsf_header_t *) {}
void RXEndpoint::registerParameters() {}
void RXEndpoint::updateParameters() {}
void RxTxEndpoint::handleMspGetRxTxConfig(crsf_ext_header_t *) {}
void RxTxEndpoint::handleMspSetRxTxConfig(crsf_ext_header_t *) {}

RXEndpoint crsfReceiver;
void wmRxHooksObserve(const WmRx::Commands *commands);

namespace
{
struct PixelWrite
{
    int index;
    uint32_t color;
};
std::vector<PixelWrite> writes;
void writePixel(int index, uint32_t color) { writes.push_back({index, color}); }

void setGroup(uint8_t address, uint8_t bits)
{
    uint8_t frame[] = {0xee, 8, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_BROADCAST,
                       CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_COMMAND_SWITCH,
                       CRSF_SUBCMD_SWITCH_SET, address, bits, 0};
    TEST_ASSERT_TRUE(crsfReceiver.handleWmMessage(reinterpret_cast<crsf_header_t *>(frame)));
}

void setFirstColor()
{
    uint8_t frame[] = {0xee, 10, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_BROADCAST,
                       CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_COMMAND_SWITCH,
                       CRSF_SUBCMD_SWITCH_SETRGB, 248, 1, 0x0f, 0x12, 0};
    TEST_ASSERT_TRUE(crsfReceiver.handleWmMessage(reinterpret_cast<crsf_header_t *>(frame)));
}
}

void wmRgbPreservesStatusAndSwitchLedMapping()
{
    wmRxHooksObserve(&crsfReceiver);
    const uint8_t leds[] = {4, 15, 2, 10, 3, 6, 9, 1, 7, 5};
    writes.clear();
    TEST_ASSERT_EQUAL_UINT8(10, WmRgb::statusLedCount(10));
    WmRgb::updateSwitchLeds(leds, 10, writePixel);
    TEST_ASSERT_EQUAL_UINT(0, writes.size());
    TEST_ASSERT_EQUAL_INT(100, WmRgb::connectedUpdateInterval(50));

    setGroup(248, 0x05);
    setGroup(249, 0x01);
    TEST_ASSERT_EQUAL_UINT8(1, WmRgb::statusLedCount(10));
    WmRgb::updateSwitchLeds(leds, 10, writePixel);
    TEST_ASSERT_EQUAL_UINT(9, writes.size());
    for (unsigned i = 0; i < writes.size(); ++i)
        TEST_ASSERT_EQUAL_INT(leds[i + 1], writes[i].index);
    TEST_ASSERT_EQUAL_HEX32(0x002000, writes[0].color);
    TEST_ASSERT_EQUAL_HEX32(0, writes[1].color);
    TEST_ASSERT_EQUAL_HEX32(0x002000, writes[2].color);
    TEST_ASSERT_EQUAL_HEX32(0x002000, writes[8].color);

    setFirstColor();
    writes.clear();
    WmRgb::updateSwitchLeds(leds, 10, writePixel);
    TEST_ASSERT_EQUAL_UINT(9, writes.size());
    TEST_ASSERT_EQUAL_HEX32(0xf01020, writes[0].color);

    setGroup(248, 0);
    writes.clear();
    WmRgb::updateSwitchLeds(leds, 10, writePixel);
    TEST_ASSERT_EQUAL_UINT8(1, WmRgb::statusLedCount(10));
    TEST_ASSERT_EQUAL_UINT(9, writes.size());
    TEST_ASSERT_EQUAL_HEX32(0, writes[0].color);
    TEST_ASSERT_EQUAL_HEX32(0x002000, writes[8].color);

    writes.clear();
    WmRgb::updateSwitchLeds(leds, 1, writePixel);
    TEST_ASSERT_EQUAL_UINT(0, writes.size());

    uint8_t manyLeds[67];
    for (unsigned i = 0; i < sizeof(manyLeds); ++i)
        manyLeds[i] = i;
    setGroup(255, 0x80);
    WmRgb::updateSwitchLeds(manyLeds, sizeof(manyLeds), writePixel);
    TEST_ASSERT_EQUAL_UINT(66, writes.size());
    TEST_ASSERT_EQUAL_HEX32(0x002000, writes[63].color);
    TEST_ASSERT_EQUAL_HEX32(0, writes[64].color);
}
