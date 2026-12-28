#include "WmMultiSwitch.h"
#include "WmMultiSwitchDevice.h"
#include <unity.h>

using namespace WmMultiSwitch;

void setUp() {}
void tearDown() {}

void wmRawHookPreservesRoutingAndOrder();
void wmMessageHookHandlesSwitchesAndLeavesOtherCommandsAlone();
void wmHookPreservesCommandCrcAndExtraChannels();
void wmRgbPreservesStatusAndSwitchLedMapping();
void wmRgbDisabledKeepsStandardLedBehavior();
void wmServoOutputsPreservePinOwnershipAndUpdates();
void wmServoWifiReleasesOnlyOwnedResources();
void wmLegacyServoPreservesSwitchAndFailsafe();
void standardServoKeepsInversionAndPulseWidth();
void wmRxParameterModesPreserveIndicesAndPinRules();
void wmRxParameterSerial3KeepsModeIndices();
void wmRxParameterRegistrationKeepsOrderAndGating();
void standardRxParametersKeepOriginalModes();
void wmLegacyRxParametersKeepDisabledMode();
void wmWebPreservesWifiSafetyAndPwmFeatures();
void wmSerialReconfiguresOnlyPendingCrsfPortsInWifi();

static void addressingAndOwnership()
{
    Settings cfg;
    cfg.groups[0] = {{1, 2, 0, 0}};
    cfg.output[1].follow = 1;
    cfg.master = 10;
    Engine engine;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    const uint8_t set[] = {Engine::Set, 0, 7};
    const uint8_t mirror[] = {Engine::Mirror, 10, 2};
    const uint8_t virtualSet[] = {Engine::Set4, 1, 0, 3};
    TEST_ASSERT_TRUE(engine.command(set, sizeof(set), false, 1));
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[1]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[2]);
    TEST_ASSERT_FALSE(engine.command(mirror, sizeof(mirror), false, 2));
    TEST_ASSERT_TRUE(engine.command(mirror, sizeof(mirror), true, 2));
    TEST_ASSERT_TRUE(engine.command(virtualSet, sizeof(virtualSet), false, 2));
    engine.tick(2, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[1]);
}

static void rejectsTruncatedMultiSetAndLimitsProportionalDuty()
{
    Settings cfg;
    cfg.output[0].pwm = 2;
    cfg.output[1].pwm = 3;
    cfg.dim = 1;
    Engine engine;
    engine.configure(cfg);
    const uint8_t set[] = {Engine::Set4M, 2, 0, 0, 4, 1, 0, 0};
    const uint8_t prop[] = {Engine::Prop, 0, 0, 255};
    const uint8_t global[] = {Engine::Prop, 1, 4, 25};
    TEST_ASSERT_FALSE(engine.command(prop, sizeof(prop), false, 1));
    engine.tick(1, true, 0xff);
    TEST_ASSERT_FALSE(engine.command(set, sizeof(set) - 1, false, 1));
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[1]);
    TEST_ASSERT_TRUE(engine.command(set, sizeof(set), false, 2));
    TEST_ASSERT_TRUE(engine.command(prop, sizeof(prop), false, 2));
    TEST_ASSERT_TRUE(engine.command(global, sizeof(global), false, 2));
    engine.tick(2, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(25, engine.duties()[1]);
}

static void chainsOnceAndStopsWithoutEcho()
{
    Settings cfg;
    cfg.patterns[0].mode = 6;
    cfg.patterns[0].members = {{1, 2}};
    cfg.patterns[0].onTime = cfg.patterns[0].offTime = 1;
    cfg.patterns[0].next = 11;
    cfg.patterns[0].group = 5;
    Engine engine;
    engine.configure(cfg);
    engine.tick(0, true, 0xff);
    const uint8_t on[] = {Engine::Set, 1, 16};
    TEST_ASSERT_TRUE(engine.command(on, sizeof(on), false, 0));
    for (uint32_t t = 0; t <= 60; t += 10)
    {
        engine.tick(t, true, 0xff);
        TEST_ASSERT_EQUAL_UINT8(t == 0 || t == 40 ? 100 : 0, engine.duties()[0]);
        TEST_ASSERT_EQUAL_UINT8(t == 20 ? 100 : 0, engine.duties()[1]);
    }
    Packet result;
    TEST_ASSERT_TRUE(engine.pop(result));
    TEST_ASSERT_EQUAL_UINT8(Engine::Start, result.command);
    TEST_ASSERT_EQUAL_UINT8(11, result.address);
    TEST_ASSERT_EQUAL_UINT8(4, result.value);
    TEST_ASSERT_FALSE(engine.pop(result));
    const uint8_t start[] = {Engine::Start, 1, 4};
    const uint8_t stop[] = {Engine::Stop, 5};
    TEST_ASSERT_TRUE(engine.command(start, sizeof(start), true, 61));
    engine.tick(61, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    TEST_ASSERT_TRUE(engine.command(stop, sizeof(stop), true, 62));
    engine.tick(62, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    TEST_ASSERT_FALSE(engine.pop(result));
}

static void freezeOnHoldAndClearPatternOnFailsafe()
{
    Settings cfg;
    cfg.patterns[0].mode = 1;
    cfg.patterns[0].members = {{1, 2}};
    cfg.patterns[0].onTime = cfg.patterns[0].offTime = 1;
    cfg.failsafe = 2;
    cfg.failsafeMask = 4;
    Engine engine;
    const uint8_t on[] = {Engine::Set, 1, 16};
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    engine.command(on, sizeof(on), false, 1);
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    engine.tick(5, false, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[2]);
    for (uint32_t t = 6; t < 80; ++t)
    {
        engine.tick(t, true, 0xff);
        TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
        TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[1]);
    }
    cfg.failsafe = 0;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    engine.command(on, sizeof(on), false, 1);
    engine.tick(1, true, 0xff);
    engine.tick(99, false, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
}

static void effectsCrossClockWrap()
{
    Settings cfg;
    cfg.texts[0] = {{'E'}};
    cfg.output[0].effect = 2;
    cfg.output[1].effect = 1;
    cfg.output[1].flashes = 2;
    cfg.dit = 1;
    Engine engine;
    engine.configure(cfg);
    const uint32_t start = UINT32_MAX - 10;
    engine.tick(start, true, 3);
    const uint8_t set[] = {Engine::Set, 0, 3};
    engine.command(set, sizeof(set), false, start);
    engine.tick(start, true, 3);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[1]);
    engine.tick(start + 50, true, 3);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[1]);
    engine.tick(start + 100, true, 3);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[1]);
    engine.tick(start + 150, true, 3);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[1]);
}

static void uartRequiresLocalValidCommandsAndExpiresAcrossClockWrap()
{
    Settings cfg;
    cfg.physical = 8;
    cfg.virtualAddress = 9;
    const uint8_t local[] = {Engine::Set, 8, 1};
    const uint8_t foreign[] = {Engine::Set4, 7, 0, 1};
    const uint8_t mixed[] = {Engine::Set4M, 2, 2, 0, 1, 9, 0, 1};
    const uint8_t empty[] = {Engine::Set4M, 0};
    const uint8_t dim[] = {Engine::Prop, 9, 4, 90};
    TEST_ASSERT_TRUE(Engine::addressedCommand(cfg, local, sizeof(local)));
    TEST_ASSERT_FALSE(Engine::addressedCommand(cfg, foreign, sizeof(foreign)));
    TEST_ASSERT_TRUE(Engine::addressedCommand(cfg, mixed, sizeof(mixed)));
    TEST_ASSERT_FALSE(Engine::addressedCommand(cfg, mixed, sizeof(mixed) - 1));
    TEST_ASSERT_FALSE(Engine::addressedCommand(cfg, empty, sizeof(empty)));
    TEST_ASSERT_FALSE(Engine::addressedCommand(cfg, dim, sizeof(dim)));
    cfg.dim = 1;
    TEST_ASSERT_TRUE(Engine::addressedCommand(cfg, dim, sizeof(dim)));

    UartLink link;
    TEST_ASSERT_FALSE(link.active(0));
    link.refresh(UINT32_MAX - 10);
    TEST_ASSERT_TRUE(link.active(988));
    TEST_ASSERT_FALSE(link.active(989));
    TEST_ASSERT_FALSE(link.active(UINT32_MAX - 10));
    link.refresh(0);
    TEST_ASSERT_TRUE(link.active(0));
}

static void handsetBroadcastUsesTheLocalPayloadAddress()
{
    Settings cfg;
    uint8_t command[] = {CRSF_SYNC_BYTE, 8, CRSF_FRAMETYPE_COMMAND,
                        CRSF_ADDRESS_CRSF_RECEIVER, CRSF_ADDRESS_RADIO_TRANSMITTER,
                        CRSF_COMMAND_SWITCH, Engine::Set, cfg.physical, 1, 0};
    const auto *frame = reinterpret_cast<const crsf_header_t *>(command);
    TEST_ASSERT_EQUAL_UINT(3, addressedSwitchPayloadSize(cfg, frame));
    command[3] = CRSF_ADDRESS_BROADCAST;
    TEST_ASSERT_EQUAL_UINT(3, addressedSwitchPayloadSize(cfg, frame));
    command[7] = 42;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));
    command[7] = cfg.physical;
    command[6] = Engine::Mirror;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));
    command[6] = Engine::Set;
    command[2] = CRSF_FRAMETYPE_PARAMETER_WRITE;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));
    TEST_ASSERT_FALSE(isUartRcFrame(frame));
    command[2] = CRSF_FRAMETYPE_COMMAND;
    command[1] = 7;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));
    command[4] = CRSF_ADDRESS_FLIGHT_CONTROLLER;
    command[1] = 8;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));
}

static void edgeTxCommandCrcIsValidatedAndNotPassedToTheEngine()
{
    Settings cfg;
    Engine engine;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    uint8_t set4[] = {0xee, 10, 0x32, 0x00, 0xea, 0xa1, 0x07, 0x00, 0x00, 0x01, 0xc4, 0x9a};
    const auto *frame = reinterpret_cast<const crsf_header_t *>(set4);
    const auto size = addressedSwitchPayloadSize(cfg, frame);
    TEST_ASSERT_EQUAL_UINT(4, size);
    TEST_ASSERT_TRUE(engine.command(set4 + 6, size, false, 1));
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);

    set4[10] ^= 1;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));

    const uint8_t set4m[] = {0xee, 14, 0x32, 0x00, 0xea, 0xa1, 0x09, 0x02, 42, 0, 0, 0, 0, 1, 0x48, 0x95};
    frame = reinterpret_cast<const crsf_header_t *>(set4m);
    TEST_ASSERT_EQUAL_UINT(8, addressedSwitchPayloadSize(cfg, frame));
    cfg.physical = 8;
    TEST_ASSERT_EQUAL_UINT(0, addressedSwitchPayloadSize(cfg, frame));
}

static void uartRequiresAnExactRcFrameLength()
{
    uint8_t rc[28] = {CRSF_SYNC_BYTE, 24, CRSF_FRAMETYPE_RC_CHANNELS_PACKED};
    const auto *frame = reinterpret_cast<const crsf_header_t *>(rc);
    TEST_ASSERT_TRUE(isUartRcFrame(frame));
    rc[1] = 25;
    TEST_ASSERT_TRUE(isUartRcFrame(frame));
    rc[1] = 23;
    TEST_ASSERT_FALSE(isUartRcFrame(frame));
    rc[1] = 26;
    TEST_ASSERT_FALSE(isUartRcFrame(frame));
}

static void transportSelectionIgnoresInitialHoldBounceAndLongPress()
{
    BootTransportButton button(0, true);
    TEST_ASSERT_FALSE(button.pressedAndReleased(100, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(125, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(200, true));
    TEST_ASSERT_FALSE(button.pressedAndReleased(205, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(230, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(300, true));
    TEST_ASSERT_FALSE(button.pressedAndReleased(325, true));
    TEST_ASSERT_FALSE(button.pressedAndReleased(825, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(850, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(900, true));
    TEST_ASSERT_FALSE(button.pressedAndReleased(925, true));
    TEST_ASSERT_FALSE(button.pressedAndReleased(960, false));
    TEST_ASSERT_FALSE(button.pressedAndReleased(980, false));
    TEST_ASSERT_TRUE(button.pressedAndReleased(985, false));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(addressingAndOwnership);
    RUN_TEST(rejectsTruncatedMultiSetAndLimitsProportionalDuty);
    RUN_TEST(chainsOnceAndStopsWithoutEcho);
    RUN_TEST(freezeOnHoldAndClearPatternOnFailsafe);
    RUN_TEST(effectsCrossClockWrap);
    RUN_TEST(uartRequiresLocalValidCommandsAndExpiresAcrossClockWrap);
    RUN_TEST(handsetBroadcastUsesTheLocalPayloadAddress);
    RUN_TEST(edgeTxCommandCrcIsValidatedAndNotPassedToTheEngine);
    RUN_TEST(uartRequiresAnExactRcFrameLength);
    RUN_TEST(transportSelectionIgnoresInitialHoldBounceAndLongPress);
    RUN_TEST(wmRawHookPreservesRoutingAndOrder);
    RUN_TEST(wmMessageHookHandlesSwitchesAndLeavesOtherCommandsAlone);
    RUN_TEST(wmHookPreservesCommandCrcAndExtraChannels);
    RUN_TEST(wmRgbPreservesStatusAndSwitchLedMapping);
    RUN_TEST(wmRgbDisabledKeepsStandardLedBehavior);
    RUN_TEST(wmServoOutputsPreservePinOwnershipAndUpdates);
    RUN_TEST(wmServoWifiReleasesOnlyOwnedResources);
    RUN_TEST(wmLegacyServoPreservesSwitchAndFailsafe);
    RUN_TEST(standardServoKeepsInversionAndPulseWidth);
    RUN_TEST(wmRxParameterModesPreserveIndicesAndPinRules);
    RUN_TEST(wmRxParameterSerial3KeepsModeIndices);
    RUN_TEST(wmRxParameterRegistrationKeepsOrderAndGating);
    RUN_TEST(standardRxParametersKeepOriginalModes);
    RUN_TEST(wmLegacyRxParametersKeepDisabledMode);
    RUN_TEST(wmWebPreservesWifiSafetyAndPwmFeatures);
    RUN_TEST(wmSerialReconfiguresOnlyPendingCrsfPortsInWifi);
    return UNITY_END();
}
