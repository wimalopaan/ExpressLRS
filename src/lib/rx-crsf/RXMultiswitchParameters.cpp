#if defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(TARGET_RX) && defined(PLATFORM_ESP32) && !defined(UNIT_TEST)
#include "RXEndpoint.h"
#include "WmMultiSwitchDevice.h"
#include "WmRxParameters.h"

#include <algorithm>
#include <cstring>

namespace
{
using WmMultiSwitch::Settings;
using WmRxParameters::multiswitch;
folderParameter output{{"Outputs", CRSF_FOLDER}};
folderParameter group{{"Virtual Groups", CRSF_FOLDER}};
folderParameter pattern{{"Patterns", CRSF_FOLDER}};
folderParameter morse{{"Morse", CRSF_FOLDER}};

#define NUMBER(name, min, max, unit) {{name, CRSF_UINT8}, {{min, min, max}}, unit}
int8Parameter outputIndex = NUMBER("Output", 1, 8, "");
int8Parameter groupIndex = NUMBER("Group (V1-V4)", 1, 4, "");
int8Parameter groupMember = NUMBER("Member Slot", 1, 4, "");
int8Parameter patternIndex = NUMBER("Pattern (V5-V8)", 1, 4, "");
int8Parameter patternMember = NUMBER("Member Slot", 1, 8, "");
int8Parameter textIndex = NUMBER("Text Line", 1, 4, "");
int8Parameter textPosition = NUMBER("Character Position", 1, 15, "");
constexpr char alphabet[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,:;?!-=+";
int8Parameter textCharacter = NUMBER("Character (0=end)", 0, sizeof(alphabet) - 1, "");
char textValue[16]{};
stringParameter textPreview{{"Text", CRSF_INFO}, textValue};
selectionParameter action{{"Output Test", CRSF_TEXT_SELECTION}, 0, "Operate;Test Off;Test On", ""};
selectionParameter fourStateMode{{"4-State-Mode", CRSF_TEXT_SELECTION}, 0, "Binary;Off/On/Blink", ""};
selectionParameter patternAction{{"Pattern Test", CRSF_TEXT_SELECTION}, 0, "Operate;Test Stop;Test Start", ""};
commandParameter reset{{"Reset Multiswitch", CRSF_COMMAND}, lcsIdle, ""};

unsigned selected(const int8Parameter &field) { return field.properties.u.value - 1; }

struct Number
{
    folderParameter &parent;
    int8Parameter field;
    uint8_t &(*value)(Settings &);
};

struct Choice
{
    folderParameter &parent;
    selectionParameter field;
    uint8_t &(*value)(Settings &);
};

#define FIELD(folder, name, min, max, unit, member) \
    {folder, NUMBER(name, min, max, unit), [](Settings &s) -> uint8_t & { return s.member; }}
#define CHOICE(folder, name, options, member) \
    {folder, {{name, CRSF_TEXT_SELECTION}, 0, options, ""}, [](Settings &s) -> uint8_t & { return s.member; }}

Number numbers[] = {
    FIELD(multiswitch, "Switch Address", 0, 255, "", physical),
    FIELD(multiswitch, "Virtual Address", 0, 255, "", virtualAddress),
    FIELD(multiswitch, "Master Address", 0, 255, "", master),
    FIELD(multiswitch, "Failsafe Bits", 0, 255, "", failsafeMask),
    FIELD(output, "On Duty", 0, 100, "%", output[selected(outputIndex)].duty),
    FIELD(output, "Flash On", 1, 255, "x50ms", output[selected(outputIndex)].onTime),
    FIELD(output, "Flash Pause", 1, 255, "x50ms", output[selected(outputIndex)].offTime),
    FIELD(output, "Flashes", 1, 255, "", output[selected(outputIndex)].flashes),
    FIELD(group, "Member Output", 0, 8, "", groups[selected(groupIndex)][selected(groupMember)]),
    FIELD(pattern, "Member Output", 0, 8, "", patterns[selected(patternIndex)].members[selected(patternMember)]),
    FIELD(pattern, "Step On", 1, 255, "x10ms", patterns[selected(patternIndex)].onTime),
    FIELD(pattern, "Step Pause", 1, 255, "x10ms", patterns[selected(patternIndex)].offTime),
    FIELD(pattern, "Next Address", 0, 255, "", patterns[selected(patternIndex)].next),
    FIELD(pattern, "Stop Group", 0, 255, "", patterns[selected(patternIndex)].group),
    FIELD(morse, "Dit", 1, 255, "x100ms", dit),
    FIELD(morse, "Dah", 1, 255, "x100ms", dah),
    FIELD(morse, "Symbol Gap", 1, 255, "x100ms", gap),
    FIELD(morse, "Letter Gap", 1, 255, "x100ms", letterGap),
    FIELD(morse, "Word Gap", 1, 255, "x100ms", wordGap),
};

Choice choices[] = {
    CHOICE(multiswitch, "Virtual Groups", "Off;On", virtuals),
    CHOICE(multiswitch, "Global Dimming", "Off;On", dim),
    CHOICE(multiswitch, "Publish State", "Off;On", publish),
    CHOICE(multiswitch, "Status Telemetry", "Off;On", status),
    CHOICE(multiswitch, "Failsafe", "Hold;All Off;Bits", failsafe),
    CHOICE(output, "PWM", "Off;Local;Remote;Global x Local", output[selected(outputIndex)].pwm),
    CHOICE(output, "Effect", "None;Interval;Morse", output[selected(outputIndex)].effect),
    CHOICE(output, "Follow Master", "Off;On", output[selected(outputIndex)].follow),
    CHOICE(pattern, "Direction", "Off;Forward;Reverse;Bounce;Once Forward;Once Reverse;Once Bounce", patterns[selected(patternIndex)].mode),
};
#undef FIELD
#undef CHOICE
#undef NUMBER

void refresh()
{
    auto value = WmMultiSwitch::getSettings();
    for (auto &n : numbers) n.field.properties.u.value = n.value(value);
    for (auto &c : choices) c.field.value = c.value(value);
    fourStateMode.value = (value.fourStateMask >> selected(outputIndex)) & 1U;
    const auto &text = value.texts[selected(textIndex)];
    memcpy(textValue, text.data(), text.size());
    const char ch = text[selected(textPosition)];
    const auto found = std::find(alphabet, alphabet + sizeof(alphabet) - 1, ch);
    textCharacter.properties.u.value = ch && *found ? found - alphabet + 1 : 0;
}
}

void RXEndpoint::registerMultiswitchParameters()
{
    registerParameter(&output, nullptr, multiswitch.common.id);
    registerParameter(&group, nullptr, multiswitch.common.id);
    registerParameter(&pattern, nullptr, multiswitch.common.id);
    registerParameter(&morse, nullptr, multiswitch.common.id);

    const auto select = [](propertiesCommon *item, uint8_t arg) {
        reinterpret_cast<int8Parameter *>(item)->properties.u.value = arg;
        refresh();
    };
    registerParameter(&outputIndex, select, output.common.id);
    registerParameter(&groupIndex, select, group.common.id);
    registerParameter(&groupMember, select, group.common.id);
    registerParameter(&patternIndex, select, pattern.common.id);
    registerParameter(&patternMember, select, pattern.common.id);
    registerParameter(&textIndex, select, morse.common.id);
    registerParameter(&textPosition, select, morse.common.id);
    registerParameter(&textPreview, nullptr, morse.common.id);
    registerParameter(&textCharacter, [](propertiesCommon *, uint8_t arg) {
        auto value = WmMultiSwitch::getSettings();
        auto &text = value.texts[selected(textIndex)];
        const unsigned pos = selected(textPosition);
        if (arg)
        {
            std::replace(text.begin(), text.begin() + pos, '\0', ' ');
            text[pos] = alphabet[arg - 1];
        }
        else std::fill(text.begin() + pos, text.end(), '\0');
        WmMultiSwitch::setSettings(value);
        refresh();
    }, morse.common.id);

    for (auto &number : numbers)
    {
        const auto access = number.value;
        registerParameter(&number.field, [access](propertiesCommon *, uint8_t arg) {
            auto value = WmMultiSwitch::getSettings();
            access(value) = arg;
            WmMultiSwitch::setSettings(value);
            refresh();
        }, number.parent.common.id);
    }
    for (auto &choice : choices)
    {
        const auto access = choice.value;
        registerParameter(&choice.field, [access](propertiesCommon *, uint8_t arg) {
            auto value = WmMultiSwitch::getSettings();
            access(value) = arg;
            WmMultiSwitch::setSettings(value);
            refresh();
        }, choice.parent.common.id);
    }

    registerParameter(&fourStateMode, [](propertiesCommon *, uint8_t arg) {
        auto value = WmMultiSwitch::getSettings();
        const uint8_t bit = 1U << selected(outputIndex);
        value.fourStateMask = arg ? value.fourStateMask | bit : value.fourStateMask & ~bit;
        WmMultiSwitch::setSettings(value);
        refresh();
    }, output.common.id);
    registerParameter(&action, [](propertiesCommon *, uint8_t arg) {
        action.value = patternAction.value = arg;
        WmMultiSwitch::test(selected(outputIndex), arg);
    }, output.common.id);
    registerParameter(&patternAction, [](propertiesCommon *, uint8_t arg) {
        action.value = patternAction.value = arg;
        WmMultiSwitch::test(WmMultiSwitch::Outputs + selected(patternIndex), arg);
    }, pattern.common.id);

    registerParameter(&reset, [this](propertiesCommon *, uint8_t arg) {
        if (arg == lcsClick)
            sendCommandResponse(&reset, lcsAskConfirm, "Reset switch settings?");
        else if (arg == lcsConfirmed && reset.step == lcsAskConfirm)
        {
            WmMultiSwitch::setSettings(Settings{});
            refresh();
            sendCommandResponse(&reset, lcsIdle, "Reset");
        }
        else if (arg != lcsQuery)
            sendCommandResponse(&reset, lcsIdle, "");
    }, multiswitch.common.id);
    refresh();
}
#endif
