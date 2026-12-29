#define WMEXTENSION 1
#include "WmMultiSwitch.h"
#include "WmMultiSwitchDevice.h"
#include <unity.h>
#include <cstring>

#define HAS_WM_I2C_INPUTS
#include "../../lib/ADC/WmI2cInputValues.h"
#include "../../lib/WmMultiSwitch/WmMultiSwitchStorage.h"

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
void wmFourStateMenuSelectsPerOutput();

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

static void pcalSplitPositionsDriveDistinctOutputs()
{
    Settings cfg;
    Engine engine;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    for (uint8_t position = 0; position <= 2; ++position)
    {
        const WmI2cInputs::SwitchGroup groups[] = {
            {0, uint16_t(WmI2cInputs::switchOutputValue(position, WmInputConfig::TwoOutputs) << 4)},
            {42, 0}
        };
        uint8_t payload[9];
        const uint8_t length = WmI2cInputs::encodeSwitchPayload(payload, groups, 2);
        TEST_ASSERT_TRUE(engine.command(payload + 1, length - 1, false, position + 2));
        engine.tick(position + 2, true, 0xff);
        TEST_ASSERT_EQUAL_UINT8(position == 1 ? 100 : 0, engine.duties()[2]);
        TEST_ASSERT_EQUAL_UINT8(position == 2 ? 100 : 0, engine.duties()[3]);
    }
}

static void fourStateControlsBlinkWithoutRestarting()
{
    Settings cfg;
    cfg.fourStateMask = 1;
    cfg.output[0].effect = 2;
    cfg.output[0].onTime = 1;
    cfg.output[0].offTime = 2;
    cfg.output[0].flashes = 1;
    Engine engine;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    uint8_t set4[] = {Engine::Set4, 0, 0, 1};
    TEST_ASSERT_TRUE(engine.command(set4, sizeof(set4), false, 1));
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    engine.tick(500, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);

    set4[3] = 2;
    engine.command(set4, sizeof(set4), false, 501);
    engine.tick(501, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    engine.command(set4, sizeof(set4), false, 551);
    engine.tick(551, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    engine.tick(651, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);

    set4[3] = 3;
    engine.command(set4, sizeof(set4), false, 652);
    engine.tick(652, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    set4[3] = 0;
    engine.command(set4, sizeof(set4), false, 653);
    engine.tick(653, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);

    const uint8_t set4m[] = {Engine::Set4M, 2, 42, 0, 0, 0, 0, 6};
    TEST_ASSERT_TRUE(engine.command(set4m, sizeof(set4m), false, 654));
    engine.tick(654, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[1]);
    engine.tick(704, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[1]);
    engine.tick(705, false, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[1]);
}

static void fourStateKeepsSetAndVirtualBehavior()
{
    Settings cfg;
    cfg.fourStateMask = 1;
    cfg.output[0].effect = 1;
    cfg.groups[0] = {{1, 0, 0, 0}};
    Engine engine;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    const uint8_t virtualSet4[] = {Engine::Set4, 1, 0, 2};
    TEST_ASSERT_TRUE(engine.command(virtualSet4, sizeof(virtualSet4), false, 1));
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(100, engine.duties()[0]);
    engine.tick(51, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);

    cfg.virtuals = 0;
    engine.configure(cfg);
    engine.tick(100, true, 0xff);
    const uint8_t binarySet[] = {Engine::Set, 0, 1};
    engine.command(binarySet, sizeof(binarySet), false, 100);
    engine.tick(100, true, 0xff);
    engine.tick(150, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
}

static void fourStateGatesRemotePwm()
{
    Settings cfg;
    cfg.fourStateMask = 1;
    cfg.output[0].pwm = 2;
    Engine engine;
    engine.configure(cfg);
    engine.tick(1, true, 0xff);
    const uint8_t prop[] = {Engine::Prop, 0, 0, 60};
    engine.command(prop, sizeof(prop), false, 1);
    const uint8_t off[] = {Engine::Set4, 0, 0, 0};
    engine.command(off, sizeof(off), false, 1);
    engine.tick(1, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
    const uint8_t blink[] = {Engine::Set4, 0, 0, 2};
    engine.command(blink, sizeof(blink), false, 2);
    engine.tick(2, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(60, engine.duties()[0]);
    engine.tick(52, true, 0xff);
    TEST_ASSERT_EQUAL_UINT8(0, engine.duties()[0]);
}

struct MemorySwitchStorage
{
    std::array<uint8_t, 512> bytes{};
    template<typename T> void Get(unsigned offset, T &value)
    {
        std::memcpy(&value, bytes.data() + offset, sizeof(value));
    }
};

static void fourStateStorageMigratesLegacyAndRejectsDamage()
{
    struct LegacySettings
    {
        uint8_t physical = 0, virtualAddress = 1, virtuals = 1, dim = 0, master = 0, publish = 0;
        uint8_t failsafe = 1, failsafeMask = 0, status = 1;
        uint8_t dit = 3, dah = 6, gap = 3, letterGap = 3, wordGap = 9;
        std::array<Settings::Output, Outputs> output{};
        std::array<std::array<uint8_t, 4>, 4> groups{};
        std::array<Settings::Pattern, 4> patterns{};
        std::array<std::array<char, 15>, 4> texts{};
    };
    static_assert(sizeof(LegacySettings) == Storage::LegacySize, "Legacy record layout");
    LegacySettings old{};
    old.physical = 19;
    old.output[3].duty = 42;
    old.texts[2][0] = 'Z';
    Storage::LegacyRecord legacy{};
    legacy.magic = Storage::LegacyMagic;
    std::memcpy(legacy.settings, &old, sizeof(old));
    legacy.checksum = Storage::checksum(legacy.settings, sizeof(legacy.settings));
    MemorySwitchStorage storage;
    std::memcpy(storage.bytes.data(), &legacy, sizeof(legacy));
    Settings restored{};
    TEST_ASSERT_TRUE(Storage::load(storage, 0, restored));
    TEST_ASSERT_EQUAL_UINT8(19, restored.physical);
    TEST_ASSERT_EQUAL_UINT8(42, restored.output[3].duty);
    TEST_ASSERT_EQUAL_CHAR('Z', restored.texts[2][0]);
    TEST_ASSERT_EQUAL_UINT8(0, restored.fourStateMask);
    restored.fourStateMask = 0x88;
    const auto current = Storage::makeRecord(restored);
    std::memcpy(storage.bytes.data(), &current, sizeof(current));
    Settings reread{};
    TEST_ASSERT_TRUE(Storage::load(storage, 0, reread));
    TEST_ASSERT_EQUAL_UINT8(0x88, reread.fourStateMask);
    storage.bytes[4] ^= 1;
    TEST_ASSERT_FALSE(Storage::load(storage, 0, reread));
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
    RUN_TEST(pcalSplitPositionsDriveDistinctOutputs);
    RUN_TEST(fourStateControlsBlinkWithoutRestarting);
    RUN_TEST(fourStateKeepsSetAndVirtualBehavior);
    RUN_TEST(fourStateGatesRemotePwm);
    RUN_TEST(fourStateStorageMigratesLegacyAndRejectsDamage);
    RUN_TEST(wmFourStateMenuSelectsPerOutput);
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
