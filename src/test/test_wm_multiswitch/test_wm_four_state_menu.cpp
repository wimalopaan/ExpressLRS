#define TARGET_RX 1
#define WMEXTENSION 1
#define WMMULTISWITCH 1
#include "targets.h"
#define PLATFORM_ESP32 1

#include "unity.h"
#include "CRSFParameters.h"
#include "WmMultiSwitchDevice.h"
#include "WmRxParameters.h"
#include <string>
#include <vector>

namespace WmRxParameters
{
folderParameter multiswitch{{"Multiswitch", CRSF_FOLDER}};
}

namespace WmMultiSwitch
{
static Settings menuSettings;
Settings getSettings() { return menuSettings; }
void setSettings(const Settings &value) { menuSettings = value; }
void test(uint8_t, uint8_t) {}
}

class FourStateMenuFixture
{
public:
    struct Entry
    {
        propertiesCommon *item;
        parameterHandlerCallback callback;
    };
    std::vector<Entry> entries;
    void registerParameter(void *definition, const parameterHandlerCallback &callback = nullptr, uint8_t parent = 0)
    {
        auto *item = static_cast<propertiesCommon *>(definition);
        item->id = entries.size() + 1;
        item->parent = parent;
        entries.push_back({item, callback});
    }
    void sendCommandResponse(commandParameter *, commandStep_e, const char *) {}
    Entry &find(const char *name)
    {
        for (auto &entry : entries)
            if (std::string(entry.item->name) == name) return entry;
        TEST_FAIL_MESSAGE("Missing menu parameter");
        return entries[0];
    }
    void registerMultiswitchParameters();
};

#define RX_ENDPOINT_H
#define RXEndpoint FourStateMenuFixture
#undef UNIT_TEST
#include "../../lib/rx-crsf/RXMultiswitchParameters.cpp"
#define UNIT_TEST 1
#undef RXEndpoint

void wmFourStateMenuSelectsPerOutput()
{
    WmMultiSwitch::menuSettings = {};
    FourStateMenuFixture menu;
    menu.registerMultiswitchParameters();
    auto &mode = menu.find("4-State-Mode");
    auto *field = reinterpret_cast<selectionParameter *>(mode.item);
    TEST_ASSERT_EQUAL_STRING("Binary;Off/On/Blink", field->options);
    TEST_ASSERT_EQUAL_UINT8(0, field->value);
    mode.callback(mode.item, 1);
    TEST_ASSERT_EQUAL_HEX8(1, WmMultiSwitch::menuSettings.fourStateMask);
    auto &output = menu.find("Output");
    output.callback(output.item, 3);
    TEST_ASSERT_EQUAL_UINT8(0, field->value);
    mode.callback(mode.item, 1);
    TEST_ASSERT_EQUAL_HEX8(5, WmMultiSwitch::menuSettings.fourStateMask);
    output.callback(output.item, 1);
    TEST_ASSERT_EQUAL_UINT8(1, field->value);
    mode.callback(mode.item, 0);
    TEST_ASSERT_EQUAL_HEX8(4, WmMultiSwitch::menuSettings.fourStateMask);
}
