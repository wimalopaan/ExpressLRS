#include <unity.h>

#include "WmTxInputArbiter.h"
#include "WmTxBridgeLed.h"
#include "WmDeviceName.h"
#include "WmTxRadioMode.h"
#include "EspNowMasterLink.h"
#include "EspNowSlaveLink.h"

using WmTxBridge::Input;
using WmTxBridge::InputArbiter;

void analogArmingRequiresFreshSerialStatus();
void analogArmingHandlesClockWrapAndStaleStatus();

void setUp() {}
void tearDown() {}

static void bridgeLedShowsLinkAndWifiIndependently()
{
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(false, false, 0));
    TEST_ASSERT_FALSE(WmTxBridge::ledOn(false, false, 500));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(false, false, 1000));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(false, true, 500));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(true, true, 0));
    TEST_ASSERT_FALSE(WmTxBridge::ledOn(true, true, 100));
    TEST_ASSERT_TRUE(WmTxBridge::ledOn(true, false, 200));
}

static void bridgeAndSlaveNamesPreserveSuffixAndUtf8()
{
    char name[17] = "C3";
    WmDeviceName::setWithSuffix(name, name, " Bridge");
    TEST_ASSERT_EQUAL_STRING("C3 Bridge", name);

    WmDeviceName::setWithSuffix(name, "1234567890123456", " Bridge");
    TEST_ASSERT_EQUAL_STRING("123456789 Bridge", name);
    WmDeviceName::setWithSuffix(name, "12345678\xc3\xa4Z", " Bridge");
    TEST_ASSERT_EQUAL_STRING("12345678 Bridge", name);

    WmDeviceName::setWithSuffix(name, "1234567890123456", " Slave");
    TEST_ASSERT_EQUAL_STRING("1234567890 Slave", name);
}

static void serialPreemptsAndBridgeWaitsForTimeout()
{
    InputArbiter arbiter;
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::None), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 10));
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, 11));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 110));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::Serial), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 111));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::EspNow), static_cast<int>(arbiter.active()));
}

static void serialTrafficExtendsPriorityAcrossClockWrap()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, UINT32_MAX - 30));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 10));
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, 20));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 119));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 120));
}

static void disconnectionsReleaseOnlyTheAffectedInput()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.accept(Input::Serial, 0));
    arbiter.disconnected(Input::EspNow);
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 1));
    arbiter.disconnected(Input::Serial);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::None), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 2));
    arbiter.disconnected(Input::EspNow);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::None), static_cast<int>(arbiter.active()));
}

static void analogSerialChannelsDoNotBlockWirelessConfiguration()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 0));
    TEST_ASSERT_FALSE(arbiter.acceptSerial(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, true, 1));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::EspNow), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.acceptSerial(CRSF_FRAMETYPE_PARAMETER_READ, true, 2));
    TEST_ASSERT_FALSE(arbiter.accept(Input::EspNow, 101));
    TEST_ASSERT_TRUE(arbiter.accept(Input::EspNow, 102));
    TEST_ASSERT_TRUE(arbiter.acceptSerial(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, false, 103));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::Serial), static_cast<int>(arbiter.active()));
}

static void serialConfigurationDoesNotInterruptSelectedWirelessChannels()
{
    InputArbiter arbiter;
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, true, 0));
    TEST_ASSERT_TRUE(arbiter.acceptSerial(CRSF_FRAMETYPE_PARAMETER_WRITE, true, 1));
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, true, 2));
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, true, 3));
#endif
    TEST_ASSERT_FALSE(arbiter.acceptWireless(CRSF_FRAMETYPE_PARAMETER_READ, true, 4));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::Serial), static_cast<int>(arbiter.active()));
    TEST_ASSERT_TRUE(arbiter.acceptWireless(CRSF_FRAMETYPE_PARAMETER_READ, true, 101));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(Input::EspNow), static_cast<int>(arbiter.active()));
}

static void radioModeFollowsPinConfiguration()
{
    using WmTxBridge::classifyRadioMode;
    using WmTxBridge::RadioMode;
    const std::array<int, 5> absent{{-1, -1, -1, -1, -1}};
    const std::array<int, 5> radio{{1, 2, 3, 4, 5}};
    const std::array<int, 5> partial{{1, 2, 3, -1, 5}};
    const std::array<int, 2> noSecond{{-1, -1}};
    const std::array<int, 2> partialSecond{{6, -1}};
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Bridge), static_cast<int>(classifyRadioMode(true, absent, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(false, absent, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Transmitter), static_cast<int>(classifyRadioMode(true, radio, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Transmitter), static_cast<int>(classifyRadioMode(false, radio, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, partial, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(false, partial, noSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, absent, noSecond, {7})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, radio, partialSecond, {-1})));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(RadioMode::Invalid), static_cast<int>(classifyRadioMode(true, radio, noSecond, {-2})));
}

static void analogStartupLocksTheSelectedSource()
{
    using WmTxBridge::StartupSelection;
    using WmTxBridge::StartupSource;
    StartupSelection selection;
    selection.begin(true, UINT32_MAX - 1000);
    TEST_ASSERT_FALSE(selection.acceptWireless(1999));
    selection.expire(1999);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(StartupSource::StoppingWifi), static_cast<int>(selection.source.load()));
    TEST_ASSERT_FALSE(selection.acceptWireless(2000));
    selection.wifiStopped();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(StartupSource::Analog), static_cast<int>(selection.source.load()));
    TEST_ASSERT_FALSE(selection.acceptWireless(2001));

    selection.begin(true, 100);
    TEST_ASSERT_TRUE(selection.acceptWireless(3099));
    selection.expire(3100);
    selection.wifiStopped();
    TEST_ASSERT_EQUAL_INT(static_cast<int>(StartupSource::Wireless), static_cast<int>(selection.source.load()));
    TEST_ASSERT_TRUE(selection.acceptWireless(5000));
}

static void rfReadinessTracksTheSelectedInput()
{
    WmTxBridge::StartupSelection selection;
    std::atomic<bool> analogReady{false};
    std::atomic<uint32_t> wirelessRcMicros{0};
    TEST_ASSERT_TRUE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.begin(true, 0);
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.expire(3000);
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.wifiStopped();
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    analogReady.store(true);
    TEST_ASSERT_TRUE(selection.readyForRf(analogReady, wirelessRcMicros));
    selection.begin(true, 4000);
    TEST_ASSERT_TRUE(selection.acceptWireless(4001));
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
    wirelessRcMicros.store(4001000);
    TEST_ASSERT_TRUE(selection.readyForRf(analogReady, wirelessRcMicros));
    wirelessRcMicros.store(0);
    TEST_ASSERT_FALSE(selection.readyForRf(analogReady, wirelessRcMicros));
}

static void expiredWirelessChannelsStayInvalidAcrossClockWrap()
{
    std::atomic<uint32_t> last{UINT32_MAX - 100};
    WmTxBridge::expireWirelessRc(last, 999899);
    TEST_ASSERT_NOT_EQUAL(0, last.load());
    WmTxBridge::expireWirelessRc(last, 999900);
    TEST_ASSERT_EQUAL_UINT32(0, last.load());
    WmTxBridge::expireWirelessRc(last, UINT32_MAX - 100);
    TEST_ASSERT_EQUAL_UINT32(0, last.load());
}

static void txAndRxProfilesRejectEachOthersPackets()
{
    using namespace EspNowProtocol;
    const Uid uid{{1, 2, 3, 4, 5, 6}};
    const Mac source{{2, 0, 0, 0, 0, 1}};
    const Mac own{{2, 0, 0, 0, 0, 2}};
    Packet tx;
    writeMasterHeader(tx, uid, 1, 1, 0, 0, Profile::Tx);
    TEST_ASSERT_EQUAL_UINT8(TxVersion, tx.data[2]);
    PacketView view;
    TEST_ASSERT_TRUE(decodePacket(source, {tx.data.data(), tx.size}, uid, own, view, Profile::Tx));
    TEST_ASSERT_FALSE(decodePacket(source, {tx.data.data(), tx.size}, uid, own, view));
    Packet rx;
    writeMasterHeader(rx, uid, 1, 1, 0, NoSlot);
    TEST_ASSERT_TRUE(decodePacket(source, {rx.data.data(), rx.size}, uid, own, view));
    TEST_ASSERT_FALSE(decodePacket(source, {rx.data.data(), rx.size}, uid, own, view, Profile::Tx));
}

static EspNowProtocol::Frame makeFrame(const uint8_t type, const uint8_t marker)
{
    EspNowProtocol::Frame frame;
    frame.size = EspNowProtocol::isTxRcFrame(type) ? 26 : 8;
    frame.data[0] = CRSF_SYNC_BYTE;
    frame.data[1] = frame.size - 2;
    frame.data[2] = type;
    frame.data[3] = marker;
    frame.data[4] = CRSF_ADDRESS_CRSF_RECEIVER;
    EspNowProtocol::updateCrc(frame);
    return frame;
}

static void txProfileRejectsInvalidFramePrefixesAndPayloads()
{
    using namespace EspNowProtocol;
    const Uid uid{{1, 2, 3, 4, 5, 6}};
    const Mac source{{2, 0, 0, 0, 0, 1}};
    const Mac own{{2, 0, 0, 0, 0, 2}};
    Frame frame = makeFrame(CRSF_FRAMETYPE_DEVICE_PING, 1);
    Packet packet;
    writeMasterHeader(packet, uid, 1, 1, 0, 0, Profile::Tx);
    TEST_ASSERT_FALSE(packet.appendTx(frame));
    frame.txId = 42;
    TEST_ASSERT_TRUE(packet.appendTx(frame));
    PacketView view;
    TEST_ASSERT_TRUE(decodePacket(source, {packet.data.data(), packet.size}, uid, own, view, Profile::Tx));
    TEST_ASSERT_FALSE(decodePacket(source, {packet.data.data(), size_t(packet.size) - 1}, uid, own, view, Profile::Tx));
    packet.data[CycleHeaderSize] = 0;
    TEST_ASSERT_FALSE(decodePacket(source, {packet.data.data(), packet.size}, uid, own, view, Profile::Tx));
    packet.data[CycleHeaderSize] = 42;
    packet.data[packet.size - 1] ^= 1;
    TEST_ASSERT_FALSE(decodePacket(source, {packet.data.data(), packet.size}, uid, own, view, Profile::Tx));
}

static void txProfileTransportsUnmodifiedFramesInBothDirections()
{
    using namespace EspNowProtocol;
    const Uid uid{{1, 2, 3, 4, 5, 6}};
    const Mac masterMac{{2, 0, 0, 0, 0, 10}};
    const Mac slaveMac{{2, 0, 0, 0, 0, 11}};
    EspNowMasterLink master(Profile::Tx);
    EspNowSlaveLink slave(Profile::Tx);
    master.reset(uid, masterMac, 123, 0);
    slave.reset(uid, slaveMac, 456, 0);
    const Frame older = makeFrame(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 1);
    const Frame latest = makeFrame(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, 2);
    const Frame request = makeFrame(CRSF_FRAMETYPE_DEVICE_PING, CRSF_ADDRESS_CRSF_RECEIVER);
    const Frame response = makeFrame(CRSF_FRAMETYPE_DEVICE_INFO, CRSF_ADDRESS_CRSF_RECEIVER);
    TEST_ASSERT_TRUE(master.enqueue(older.data.data(), older.size));
    TEST_ASSERT_TRUE(master.enqueue(latest.data.data(), latest.size));
    TEST_ASSERT_TRUE(master.enqueue(request.data.data(), request.size));
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
    const Frame olderExtra = makeFrame(CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, 3);
    const Frame latestExtra = makeFrame(CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED, 4);
    TEST_ASSERT_TRUE(master.enqueue(olderExtra.data.data(), olderExtra.size));
    TEST_ASSERT_TRUE(master.enqueue(latestExtra.data.data(), latestExtra.size));
    Frame invalidExtra = latestExtra;
    invalidExtra.size = 8;
    invalidExtra.data[1] = invalidExtra.size - 2;
    updateCrc(invalidExtra);
    TEST_ASSERT_FALSE(master.enqueue(invalidExtra.data.data(), invalidExtra.size));
    const Frame *expected[] = {&latest, &latestExtra, &request};
#else
    const Frame *expected[] = {&latest, &request};
#endif

    Frame got;
    unsigned receivedMaster = 0, receivedSlave = 0;
    bool responseQueued = false;
    for (uint32_t now = 0; now < 600000 && (receivedMaster < 1 || receivedSlave < sizeof(expected) / sizeof(expected[0])); now += 25)
    {
        Packet packet;
        if (master.tick(now, packet))
        {
            master.sent(now, true);
            slave.receive(masterMac, packet.data.data(), packet.size, now);
        }
        if (!responseQueued && slave.connected(now))
        {
            TEST_ASSERT_TRUE(slave.enqueue(response.data.data(), response.size));
            responseQueued = true;
        }
        if (slave.tick(now, packet))
        {
            slave.sent(now, true);
            master.receive(slaveMac, packet.data.data(), packet.size, now);
        }
        while (slave.popFrame(got))
        {
            TEST_ASSERT_LESS_THAN_UINT(sizeof(expected) / sizeof(expected[0]), receivedSlave);
            const Frame &frame = *expected[receivedSlave++];
            TEST_ASSERT_EQUAL_UINT8(frame.size, got.size);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(frame.data.data(), got.data.data(), got.size);
        }
        while (master.popFrame(got))
        {
            ++receivedMaster;
            TEST_ASSERT_EQUAL_UINT8(response.size, got.size);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(response.data.data(), got.data.data(), got.size);
        }
    }
    TEST_ASSERT_EQUAL_UINT(sizeof(expected) / sizeof(expected[0]), receivedSlave);
    TEST_ASSERT_EQUAL_UINT(1, receivedMaster);

    TEST_ASSERT_TRUE(master.enqueue(older.data.data(), older.size));
    bool firstSent = false;
    bool latestSeen = false;
    unsigned olderReceived = 0;
    for (uint32_t now = 600000; now < 900000 && !latestSeen; now += 25)
    {
        Packet packet;
        if (master.tick(now, packet))
        {
            const bool hasRc = packet.data[3] == static_cast<uint8_t>(Kind::Cycle) &&
                               packet.size > CycleHeaderSize + 4 &&
                               packet.data[CycleHeaderSize + 6] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
            if (hasRc && !firstSent)
            {
                firstSent = true;
                TEST_ASSERT_EQUAL_UINT8(1, packet.data[CycleHeaderSize + 7]);
                TEST_ASSERT_TRUE(master.enqueue(latest.data.data(), latest.size));
            }
            slave.receive(masterMac, packet.data.data(), packet.size, now);
            master.sent(now, !hasRc || packet.data[CycleHeaderSize + 7] != 1);
        }
        if (slave.tick(now, packet))
        {
            master.receive(slaveMac, packet.data.data(), packet.size, now);
            slave.sent(now, true);
        }
        while (slave.popFrame(got))
        {
            if (got.data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED && got.data[3] == 2)
                latestSeen = true;
            else if (got.data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
            {
                TEST_ASSERT_EQUAL_UINT8(1, got.data[3]);
                ++olderReceived;
            }
        }
    }
    TEST_ASSERT_TRUE(firstSent);
    TEST_ASSERT_TRUE(latestSeen);
    TEST_ASSERT_EQUAL_UINT(1, olderReceived);
}

static void txRetriesDoNotDeliverCommandsTwice()
{
    using namespace EspNowProtocol;
    const Uid uid{{1, 2, 3, 4, 5, 6}};
    const Mac masterMac{{2, 0, 0, 0, 0, 20}};
    const Mac slaveMac{{2, 0, 0, 0, 0, 21}};
    EspNowMasterLink master(Profile::Tx);
    EspNowSlaveLink slave(Profile::Tx);
    master.reset(uid, masterMac, 123, 0);
    slave.reset(uid, slaveMac, 456, 0);
    const Frame request = makeFrame(CRSF_FRAMETYPE_PARAMETER_WRITE, 0x42);
    const Frame response = makeFrame(CRSF_FRAMETYPE_DEVICE_INFO, 0x43);
    TEST_ASSERT_TRUE(master.enqueue(request.data.data(), request.size));
    bool responseQueued = false;
    unsigned requestAttempts = 0, responseAttempts = 0;
    unsigned receivedRequest = 0, receivedResponse = 0;
    Frame got;
    for (uint32_t now = 0; now < 600000; now += 25)
    {
        Packet packet;
        if (master.tick(now, packet))
        {
            const bool requestSent = packet.data[3] == static_cast<uint8_t>(Kind::Cycle) &&
                                     packet.size > CycleHeaderSize;
            slave.receive(masterMac, packet.data.data(), packet.size, now);
            if (requestSent)
            {
                ++requestAttempts;
                if (requestAttempts <= 20)
                {
                    const Frame rc = makeFrame(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, requestAttempts);
                    TEST_ASSERT_TRUE(master.enqueue(rc.data.data(), rc.size));
                }
            }
            master.sent(now, !requestSent || requestAttempts > 20);
        }
        if (!responseQueued && slave.connected(now))
        {
            TEST_ASSERT_TRUE(slave.enqueue(response.data.data(), response.size));
            responseQueued = true;
        }
        if (slave.tick(now, packet))
        {
            const bool responseSent = packet.data[3] == static_cast<uint8_t>(Kind::Reply) &&
                                      packet.size > ReplyHeaderSize;
            master.receive(slaveMac, packet.data.data(), packet.size, now);
            if (responseSent)
                ++responseAttempts;
            slave.sent(now, !responseSent || responseAttempts > 1);
        }
        while (slave.popFrame(got))
        {
            if (got.data[2] == CRSF_FRAMETYPE_RC_CHANNELS_PACKED)
                continue;
            ++receivedRequest;
            TEST_ASSERT_EQUAL_UINT8_ARRAY(request.data.data(), got.data.data(), request.size);
        }
        while (master.popFrame(got))
        {
            ++receivedResponse;
            TEST_ASSERT_EQUAL_UINT8_ARRAY(response.data.data(), got.data.data(), response.size);
        }
    }
    TEST_ASSERT_EQUAL_UINT(21, requestAttempts);
    TEST_ASSERT_EQUAL_UINT(2, responseAttempts);
    TEST_ASSERT_EQUAL_UINT(1, receivedRequest);
    TEST_ASSERT_EQUAL_UINT(1, receivedResponse);
}

static void txRetryAfterSlaveTimeoutDoesNotRepeatCommand()
{
    using namespace EspNowProtocol;
    const Uid uid{{1, 2, 3, 4, 5, 6}};
    const Mac masterMac{{2, 0, 0, 0, 0, 30}};
    const Mac slaveMac{{2, 0, 0, 0, 0, 31}};
    EspNowMasterLink master(Profile::Tx);
    EspNowSlaveLink slave(Profile::Tx);
    master.reset(uid, masterMac, 123, 0);
    slave.reset(uid, slaveMac, 456, 0);
    const Frame request = makeFrame(CRSF_FRAMETYPE_PARAMETER_WRITE, 0x42);
    TEST_ASSERT_TRUE(master.enqueue(request.data.data(), request.size));
    unsigned attempts = 0, received = 0;
    Frame got;
    for (uint32_t now = 0; now < 600000; now += 25)
    {
        Packet packet;
        if (master.tick(now, packet))
        {
            const bool requestSent = packet.data[3] == static_cast<uint8_t>(Kind::Cycle) &&
                                     packet.size > CycleHeaderSize;
            slave.receive(masterMac, packet.data.data(), packet.size, now);
            if (requestSent)
                ++attempts;
            master.sent(now, !requestSent || attempts > 1);
            if (requestSent && attempts == 1)
            {
                while (slave.popFrame(got))
                    ++received;
                now += RcTimeoutUs + 10000;
            }
        }
        if (slave.tick(now, packet))
        {
            master.receive(slaveMac, packet.data.data(), packet.size, now);
            slave.sent(now, true);
        }
        while (slave.popFrame(got))
            ++received;
    }
    TEST_ASSERT_EQUAL_UINT(2, attempts);
    TEST_ASSERT_EQUAL_UINT(1, received);
}

static void discardingAnInflightReplyPreservesNewReplies()
{
    using namespace EspNowProtocol;
    const Uid uid{{1, 2, 3, 4, 5, 6}};
    const Mac masterMac{{2, 0, 0, 0, 0, 40}};
    const Mac slaveMac{{2, 0, 0, 0, 0, 41}};
    EspNowMasterLink master(Profile::Tx);
    EspNowSlaveLink slave(Profile::Tx);
    master.reset(uid, masterMac, 123, 0);
    slave.reset(uid, slaveMac, 456, 0);
    const Frame oldFrame = makeFrame(CRSF_FRAMETYPE_DEVICE_INFO, 0x11);
    const Frame newFrame = makeFrame(CRSF_FRAMETYPE_DEVICE_INFO, 0x22);
    bool queuedOld = false, switched = false, receivedNew = false;
    for (uint32_t now = 0; now < 600000 && !receivedNew; now += 25)
    {
        Packet packet;
        if (master.tick(now, packet))
        {
            master.sent(now, true);
            slave.receive(masterMac, packet.data.data(), packet.size, now);
        }
        if (!queuedOld && slave.connected(now))
        {
            TEST_ASSERT_TRUE(slave.enqueue(oldFrame.data.data(), oldFrame.size));
            queuedOld = true;
        }
        if (slave.tick(now, packet))
        {
            const bool hasFrame = packet.data[3] == static_cast<uint8_t>(Kind::Reply) &&
                                  packet.size > ReplyHeaderSize;
            if (hasFrame && !switched)
            {
                slave.discardOutgoing();
                TEST_ASSERT_TRUE(slave.enqueue(newFrame.data.data(), newFrame.size));
                switched = true;
            }
            else
                master.receive(slaveMac, packet.data.data(), packet.size, now);
            slave.sent(now, true);
        }
        Frame received;
        while (master.popFrame(received))
        {
            TEST_ASSERT_EQUAL_UINT8_ARRAY(newFrame.data.data(), received.data.data(), newFrame.size);
            receivedNew = true;
        }
    }
    TEST_ASSERT_TRUE(switched);
    TEST_ASSERT_TRUE(receivedNew);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(serialPreemptsAndBridgeWaitsForTimeout);
    RUN_TEST(bridgeLedShowsLinkAndWifiIndependently);
    RUN_TEST(bridgeAndSlaveNamesPreserveSuffixAndUtf8);
    RUN_TEST(serialTrafficExtendsPriorityAcrossClockWrap);
    RUN_TEST(disconnectionsReleaseOnlyTheAffectedInput);
    RUN_TEST(analogArmingRequiresFreshSerialStatus);
    RUN_TEST(analogArmingHandlesClockWrapAndStaleStatus);
    RUN_TEST(analogSerialChannelsDoNotBlockWirelessConfiguration);
    RUN_TEST(serialConfigurationDoesNotInterruptSelectedWirelessChannels);
    RUN_TEST(radioModeFollowsPinConfiguration);
    RUN_TEST(analogStartupLocksTheSelectedSource);
    RUN_TEST(rfReadinessTracksTheSelectedInput);
    RUN_TEST(expiredWirelessChannelsStayInvalidAcrossClockWrap);
    RUN_TEST(txAndRxProfilesRejectEachOthersPackets);
    RUN_TEST(txProfileRejectsInvalidFramePrefixesAndPayloads);
    RUN_TEST(txProfileTransportsUnmodifiedFramesInBothDirections);
    RUN_TEST(txRetriesDoNotDeliverCommandsTwice);
    RUN_TEST(txRetryAfterSlaveTimeoutDoesNotRepeatCommand);
    RUN_TEST(discardingAnInflightReplyPreservesNewReplies);
    return UNITY_END();
}
