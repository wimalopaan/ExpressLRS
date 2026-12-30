#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1
#define WMI2C_ADS1015 1
#define WMI2C_PCAL8 1

#include "unity.h"
#include "CRSFParameters.h"
#include "../../lib/ADC/WmInputConfigJson.h"
#include "../../lib/ADC/WmInputConfigStorage.h"
#include <string>
#include <vector>

namespace
{
using namespace WmInputConfig;
Config config;
bool configReady;
uint8_t changed;
const char *saveError;
unsigned saves;
unsigned reboots;
}

bool WmInputConfig::begin()
{
    config = {};
    config.sda = 4;
    config.scl = 5;
    config.gpioCount = 1;
    config.gpio[0] = 14;
    config.adsCount = 1;
    config.ads[0] = {72, 0, 992};
    config.switchCount = 1;
    config.switches[0] = {32, 0, 1, 0, 0};
    configReady = true;
    changed = 0;
    saves = reboots = 0;
    saveError = nullptr;
    return true;
}
bool WmInputConfig::ready() { return configReady; }
WmInputConfig::Config &WmInputConfig::staged() { return config; }
void WmInputConfig::markDirty(uint8_t fields) { changed |= fields; }
uint8_t WmInputConfig::dirty() { return changed; }
const char *WmInputConfig::save() { ++saves; if (!saveError) changed = 0; return saveError; }
void scheduleRebootTimeIfDisarmed(unsigned long) { ++reboots; }

class WmInputMenuFixture
{
public:
    struct Entry {
        propertiesCommon *item;
        parameterHandlerCallback callback;
        uint8_t parent;
    };
    std::vector<Entry> entries;
    std::string response;

    void registerParameter(void *definition, const parameterHandlerCallback &callback = nullptr, uint8_t parent = 0)
    {
        auto *item = static_cast<propertiesCommon *>(definition);
        item->id = entries.size() + 1;
        item->parent = parent;
        entries.push_back({item, callback, parent});
    }
    void sendCommandResponse(commandParameter *cmd, commandStep_e step, const char *message)
    {
        cmd->step = step;
        response = message;
    }
    Entry &find(const char *name, uint8_t parent)
    {
        for (auto &entry : entries)
            if (entry.parent == parent && std::string(entry.item->name) == name)
                return entry;
        TEST_FAIL_MESSAGE("Missing menu parameter");
        return entries[0];
    }
    void registerWmInputConfigParameters(uint8_t parent);
};

#define TX_MODULE_ENDPOINT_H
#define TXModuleEndpoint WmInputMenuFixture
#include "../../lib/tx-crsf/WmTxInputConfig.cpp"
#undef TXModuleEndpoint

void wmInputConfigValidatesMappingsAndPinConflicts()
{
    using namespace WmInputConfig;
    Config c{};
    c.sda = 4;
    c.scl = 5;
    c.gpioCount = 1;
    c.gpio[0] = 14;
    c.adsCount = 1;
    c.ads[0] = {72, 0, 992};
    c.switchCount = 1;
    c.switches[0] = {32, 0, 1, 0, 0};
    auto validPin = [](int pin, bool output) { return pin >= 0 && pin <= (output ? 33 : 39); };
    auto reservedPin = [](int pin, bool) { return pin == 3; };
    auto channelForPin = [](int pin) { return pin == 14 ? 16 : pin == 32 ? 4 : -1; };
    TEST_ASSERT_EQUAL_STRING("ADC2 conflicts WiFi", validateWifiPins(c, 10, channelForPin));
    c.gpio[0] = 32;
    TEST_ASSERT_NULL(validateWifiPins(c, 10, channelForPin));
    c.gpio[0] = 4;
    TEST_ASSERT_NULL(validateWifiPins(c, 10, channelForPin));
    c.gpioCount = 2;
    c.gpio[1] = 14;
    TEST_ASSERT_EQUAL_STRING("ADC2 conflicts WiFi", validateWifiPins(c, 10, channelForPin));
    c.gpio[1] = 32;
    TEST_ASSERT_NULL(validateWifiPins(c, 10, channelForPin));
    c.gpioCount = 1;
    c.gpio[0] = 14;
    TEST_ASSERT_FALSE(WmAnalogPinPolicy::rfAllowed(false, false));
    TEST_ASSERT_TRUE(WmAnalogPinPolicy::rfAllowed(false, true));
    TEST_ASSERT_TRUE(WmAnalogPinPolicy::rfAllowed(true, false));
    TEST_ASSERT_NULL(validate(c, validPin, reservedPin));
    c.gpio[0] = 3;
    TEST_ASSERT_EQUAL_STRING("Invalid or busy GPIO", validate(c, validPin, reservedPin));
    c.gpio[0] = 4;
    TEST_ASSERT_EQUAL_STRING("Invalid or busy GPIO", validate(c, validPin, reservedPin));
    c.gpio[0] = 14;
    c.gpioCount = 2;
    c.gpio[1] = 14;
    TEST_ASSERT_EQUAL_STRING("Duplicate GPIO", validate(c, validPin, reservedPin));
    c.gpioCount = 1;
    c.scl = 34;
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", validate(c, validPin, reservedPin));
    c.scl = c.sda;
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", validate(c, validPin, reservedPin));
    c.sda = c.scl = -1;
    TEST_ASSERT_EQUAL_STRING("Set I2C SDA/SCL", validate(c, validPin, reservedPin));
    c.sda = 4;
    c.scl = 5;
    c.ads[0].fallback = 171;
    TEST_ASSERT_EQUAL_STRING("Invalid ADS input", validate(c, validPin, reservedPin));
    c.ads[0].fallback = 992;
    c.switchCount = 2;
    c.switches[1] = {33, 1, 1, 0, 2};
    TEST_ASSERT_EQUAL_STRING("Duplicate group/slot", validate(c, validPin, reservedPin));
    c.switches[1].slot = 1;
    TEST_ASSERT_NULL(validate(c, validPin, reservedPin));
    c.gpioCount = maxAnalogInputs;
    TEST_ASSERT_EQUAL_STRING("Too many inputs", validate(c, validPin, reservedPin));
}

void wmInputConfigPreservesExistingBoardSpecificPins()
{
    using namespace WmInputConfig;
    Config original{};
    original.sda = 9;
    original.scl = 4;
    original.gpioCount = 1;
    original.gpio[0] = 10;
    original.switchCount = 1;
    original.switches[0] = {32, 0, 0, 0, 0};
    auto validPin = [](int pin, bool) { return pin >= 0 && pin <= 33 && (pin < 6 || pin > 11); };
    auto reservedPin = [](int pin, bool) { return pin == 3; };
    Config changed = original;
    changed.switches[0].group = 1;
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", validate(changed, validPin, reservedPin));
    TEST_ASSERT_NULL(validate(changed, validPin, reservedPin, &original));

    changed.sda = 8;
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", validate(changed, validPin, reservedPin, &original));
    changed.sda = original.sda;
    changed.scl = 3;
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", validate(changed, validPin, reservedPin, &original));
    changed.scl = 10;
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", validate(changed, validPin, reservedPin, &original));
    changed.scl = original.scl;
    changed.gpio[0] = 8;
    TEST_ASSERT_EQUAL_STRING("Invalid or busy GPIO", validate(changed, validPin, reservedPin, &original));
    changed.gpio[0] = original.sda;
    TEST_ASSERT_EQUAL_STRING("Invalid or busy GPIO", validate(changed, validPin, reservedPin, &original));
}

void wmInputConfigJsonPreservesOtherFieldsAndRejectsBadArrays()
{
    using namespace WmInputConfig;
    JsonDocument doc;
    TEST_ASSERT_FALSE(bool(deserializeJson(doc,
        "{\"serial_rx\":16,\"custom\":{\"unknown\":[1,2]},\"adc_inputs\":[14],"
        "\"i2c_sda\":4,\"i2c_scl\":5,\"i2c_analog\":[72,0,992],\"i2c_switch\":[32,0,1,0,0]}")));
    Config c{};
    TEST_ASSERT_TRUE(load(doc, c));
    TEST_ASSERT_EQUAL_UINT8(1, c.gpioCount);
    TEST_ASSERT_EQUAL_UINT8(1, c.adsCount);
    TEST_ASSERT_EQUAL_UINT8(1, c.switchCount);
    c.gpio[0] = 12;
    c.switches[0].fallback = 2;
    TEST_ASSERT_TRUE(merge(doc, c, Gpio | Switch));
    TEST_ASSERT_EQUAL_INT(16, doc["serial_rx"].as<int>());
    TEST_ASSERT_EQUAL_INT(2, doc["custom"]["unknown"][1].as<int>());
    TEST_ASSERT_EQUAL_INT(12, doc["adc_inputs"][0].as<int>());
    TEST_ASSERT_EQUAL_INT(992, doc["i2c_analog"][2].as<int>());
    TEST_ASSERT_EQUAL_INT(2, doc["i2c_switch"][4].as<int>());
    TEST_ASSERT_EQUAL_INT(4, doc["i2c_sda"].as<int>());

    doc["i2c_analog"].to<JsonArray>().add(72);
    TEST_ASSERT_FALSE(load(doc, c));
    TEST_ASSERT_EQUAL_UINT8(1, c.adsCount);
    doc["i2c_analog"] = "bad";
    TEST_ASSERT_FALSE(load(doc, c));
    doc.remove("i2c_analog");
    doc["adc_inputs"].to<JsonArray>().add(40000);
    TEST_ASSERT_FALSE(load(doc, c));
}

namespace
{
struct MemoryFs;
struct MemoryFile
{
    MemoryFs *fs;
    bool valid;
    bool writing;
    size_t position;
    explicit operator bool() const { return valid; }
    size_t write(const uint8_t *bytes, size_t length);
    void flush() {}
    void close() { valid = false; }
    size_t size() const;
    int read(uint8_t *buffer, size_t length);
};
struct MemoryFs
{
    std::string hardware = "original";
    std::string temporary;
    bool failOpen = false;
    bool failWrite = false;
    bool failRead = false;
    bool failRename = false;
    MemoryFile open(const char *, const char *mode)
    {
        const bool writing = *mode == 'w';
        if (writing && !failOpen) temporary.clear();
        return {this, !failOpen, writing, 0};
    }
    bool remove(const char *) { temporary.clear(); return true; }
    bool rename(const char *, const char *)
    {
        if (failRename) return false;
        hardware = temporary;
        temporary.clear();
        return true;
    }
};
size_t MemoryFile::write(const uint8_t *bytes, size_t length)
{
    if (fs->failWrite) return 0;
    fs->temporary.assign((const char *)bytes, length);
    return length;
}
size_t MemoryFile::size() const { return fs->temporary.size(); }
int MemoryFile::read(uint8_t *buffer, size_t length)
{
    const size_t remaining = fs->temporary.size() - position;
    if (length > remaining) length = remaining;
    memcpy(buffer, fs->temporary.data() + position, length);
    if (fs->failRead && length) buffer[0] ^= 1;
    position += length;
    return length;
}
}

void wmInputConfigWritesAtomicallyAndKeepsOriginalOnFailure()
{
    using WmInputConfig::writeLayoutAtomically;
    const std::string replacement = std::string(320, 'x');
    for (unsigned failure = 0; failure < 4; ++failure)
    {
        MemoryFs fs;
        fs.failOpen = failure == 0;
        fs.failWrite = failure == 1;
        fs.failRead = failure == 2;
        fs.failRename = failure == 3;
        TEST_ASSERT_NOT_NULL(writeLayoutAtomically(fs, replacement));
        TEST_ASSERT_EQUAL_STRING("original", fs.hardware.c_str());
    }
    MemoryFs fs;
    TEST_ASSERT_NULL(writeLayoutAtomically(fs, replacement));
    TEST_ASSERT_EQUAL_STRING(replacement.c_str(), fs.hardware.c_str());
}

void wmInputConfigMenuStagesEditsDeletesAndConfirmsSave()
{
    WmInputMenuFixture menu;
    menu.registerWmInputConfigParameters(99);
    const uint8_t setup = menu.find("Input setup", 99).item->id;
    auto *status = reinterpret_cast<stringParameter *>(menu.find("Changes", setup).item);
    TEST_ASSERT_EQUAL_STRING("No changes", status->value);
    const uint8_t gpio = menu.find("GPIO inputs", setup).item->id;
    const uint8_t ads = menu.find("ADS1015 inputs", setup).item->id;
    const uint8_t pcal = menu.find("PCAL switches", setup).item->id;
    auto &gpioEntry = menu.find("Entry", gpio);
    auto &gpioValue = menu.find("GPIO", gpio);
    gpioEntry.callback(gpioEntry.item, 2);
    gpioValue.callback(gpioValue.item, 12);
    TEST_ASSERT_EQUAL_UINT8(2, config.gpioCount);
    TEST_ASSERT_EQUAL_INT16(12, config.gpio[1]);
    TEST_ASSERT_BITS_HIGH(WmInputConfig::Gpio, changed);
    TEST_ASSERT_EQUAL_STRING("Unsaved", status->value);
    gpioEntry.callback(gpioEntry.item, 1);
    auto &deleteGpio = menu.find("Delete entry", gpio);
    deleteGpio.callback(deleteGpio.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT8(2, config.gpioCount);
    deleteGpio.callback(deleteGpio.item, lcsClick);
    deleteGpio.callback(deleteGpio.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT8(1, config.gpioCount);
    TEST_ASSERT_EQUAL_INT16(12, config.gpio[0]);
    auto &addGpio = menu.find("Add entry", gpio);
    addGpio.callback(addGpio.item, lcsClick);
    TEST_ASSERT_EQUAL_UINT8(2, config.gpioCount);
    TEST_ASSERT_EQUAL_INT16(-1, config.gpio[1]);
    gpioValue.callback(gpioValue.item, 15);
    TEST_ASSERT_EQUAL_INT16(15, config.gpio[1]);

    auto &adsEntry = menu.find("Entry", ads);
    adsEntry.callback(adsEntry.item, 2);
    auto &adsInput = menu.find("Input", ads);
    adsInput.callback(adsInput.item, 3);
    auto &fallback = menu.find("Fallback", ads);
    fallback.callback(fallback.item, 1811);
    TEST_ASSERT_EQUAL_UINT8(2, config.adsCount);
    TEST_ASSERT_EQUAL_INT16(3, config.ads[1].input);
    TEST_ASSERT_EQUAL_INT16(1811, config.ads[1].fallback);
    auto &addAds = menu.find("Add entry", ads);
    addAds.callback(addAds.item, lcsClick);
    TEST_ASSERT_EQUAL_UINT8(3, config.adsCount);
    TEST_ASSERT_EQUAL_INT16(72, config.ads[2].address);
    TEST_ASSERT_EQUAL_INT16(992, config.ads[2].fallback);
    auto &pcalEntry = menu.find("Entry", pcal);
    pcalEntry.callback(pcalEntry.item, 2);
    auto &slot = menu.find("Output", pcal);
    slot.callback(slot.item, 5);
    TEST_ASSERT_EQUAL_UINT8(2, config.switchCount);
    TEST_ASSERT_EQUAL_INT16(4, config.switches[1].slot);
    auto &addSwitch = menu.find("Add entry", pcal);
    addSwitch.callback(addSwitch.item, lcsClick);
    TEST_ASSERT_EQUAL_UINT8(3, config.switchCount);
    TEST_ASSERT_EQUAL_INT16(1, config.switches[2].slot);
    auto &sda = menu.find("I2C SDA", setup);
    sda.callback(sda.item, 18);
    TEST_ASSERT_EQUAL_INT16(18, config.sda);
    TEST_ASSERT_EQUAL_HEX8(WmInputConfig::Gpio | WmInputConfig::Ads |
                           WmInputConfig::Switch | WmInputConfig::Bus, changed);
    auto &save = menu.find("Save and reboot", setup);
    save.callback(save.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT(0, saves);
    save.callback(save.item, lcsClick);
    saveError = "Invalid I2C pins";
    save.callback(save.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT(1, saves);
    TEST_ASSERT_EQUAL_UINT(0, reboots);
    TEST_ASSERT_EQUAL_STRING("Invalid I2C pins", menu.response.c_str());
    save.callback(save.item, lcsClick);
    saveError = nullptr;
    save.callback(save.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT(2, saves);
    TEST_ASSERT_EQUAL_UINT(1, reboots);
    auto &discard = menu.find("Discard changes", setup);
    discard.callback(discard.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT8(2, config.gpioCount);
    discard.callback(discard.item, lcsClick);
    discard.callback(discard.item, lcsConfirmed);
    TEST_ASSERT_EQUAL_UINT8(1, config.gpioCount);
    TEST_ASSERT_EQUAL_STRING("No changes", status->value);
}

void wmInputConfigPcalOutputUsesOneBasedDisplay()
{
    WmInputMenuFixture menu;
    menu.registerWmInputConfigParameters(99);
    const uint8_t setup = menu.find("Input setup", 99).item->id;
    const uint8_t pcal = menu.find("PCAL switches", setup).item->id;
    menu.find("PCAL Address", pcal);
    menu.find("PCAL Input", pcal);
    menu.find("MultiSwitch Address", pcal);
    auto &output = menu.find("Output", pcal);
    auto *field = reinterpret_cast<int8Parameter *>(output.item);
    TEST_ASSERT_EQUAL_UINT8(1, field->properties.u.min);
    TEST_ASSERT_EQUAL_UINT8(8, field->properties.u.max);
    TEST_ASSERT_EQUAL_UINT8(1, field->properties.u.value);
    TEST_ASSERT_EQUAL_INT16(0, config.switches[0].slot);

    output.callback(output.item, 8);
    TEST_ASSERT_EQUAL_INT16(7, config.switches[0].slot);
    TEST_ASSERT_EQUAL_UINT8(8, field->properties.u.value);

    JsonDocument doc;
    doc.to<JsonObject>();
    TEST_ASSERT_TRUE(WmInputConfig::merge(doc, config, WmInputConfig::Switch));
    TEST_ASSERT_EQUAL_INT(7, doc["i2c_switch"][3].as<int>());

    output.callback(output.item, 1);
    TEST_ASSERT_EQUAL_INT16(0, config.switches[0].slot);
    TEST_ASSERT_EQUAL_UINT8(1, field->properties.u.value);
}

void wmInputConfigSplitOutputsValidateAndPersist()
{
    using namespace WmInputConfig;
    JsonDocument doc;
    TEST_ASSERT_FALSE(bool(deserializeJson(doc,
        "{\"i2c_sda\":4,\"i2c_scl\":5,\"i2c_switch\":[32,0,1,0,2]}")));
    Config c{};
    TEST_ASSERT_TRUE(load(doc, c));
    TEST_ASSERT_EQUAL_INT(SingleOutput, c.switches[0].mode);
    auto validPin = [](int pin, bool) { return pin >= 0 && pin <= 33; };
    auto reservedPin = [](int, bool) { return false; };
    c.switches[0].mode = TwoOutputs;
    TEST_ASSERT_NULL(validate(c, validPin, reservedPin));
    TEST_ASSERT_TRUE(merge(doc, c, Switch));
    TEST_ASSERT_EQUAL_INT(6, doc["i2c_switch"][4].as<int>());
    Config loaded{};
    TEST_ASSERT_TRUE(load(doc, loaded));
    TEST_ASSERT_EQUAL_INT(TwoOutputs, loaded.switches[0].mode);
    TEST_ASSERT_EQUAL_INT(2, loaded.switches[0].fallback);

    c.switchCount = 2;
    c.switches[1] = {32, 1, 1, 1, 0, SingleOutput};
    TEST_ASSERT_EQUAL_STRING("Duplicate group/slot", validate(c, validPin, reservedPin));
    c.switches[1].slot = 2;
    TEST_ASSERT_NULL(validate(c, validPin, reservedPin));
    c.switches[1] = {32, 1, 1, 0, 0, TwoOutputs};
    c.switches[0].mode = SingleOutput;
    c.switches[0].slot = 1;
    TEST_ASSERT_EQUAL_STRING("Duplicate group/slot", validate(c, validPin, reservedPin));
    c.switchCount = 1;
    c.switches[0].mode = TwoOutputs;
    c.switches[0].slot = 6;
    TEST_ASSERT_NULL(validate(c, validPin, reservedPin));
    c.switches[0].slot = 7;
    TEST_ASSERT_EQUAL_STRING("Two outputs need 1-7", validate(c, validPin, reservedPin));
    doc["i2c_switch"][4] = 3;
    TEST_ASSERT_FALSE(load(doc, loaded));
    doc["i2c_switch"][4] = 7;
    TEST_ASSERT_FALSE(load(doc, loaded));
}

void wmInputConfigMenuSelectsSplitOutputs()
{
    WmInputMenuFixture menu;
    menu.registerWmInputConfigParameters(99);
    const uint8_t setup = menu.find("Input setup", 99).item->id;
    const uint8_t pcal = menu.find("PCAL switches", setup).item->id;
    auto &mode = menu.find("Output mode", pcal);
    auto *field = reinterpret_cast<selectionParameter *>(mode.item);
    TEST_ASSERT_EQUAL_STRING("One output;Two outputs", field->options);
    TEST_ASSERT_EQUAL_UINT8(0, field->value);
    mode.callback(mode.item, 1);
    TEST_ASSERT_EQUAL_INT(WmInputConfig::TwoOutputs, config.switches[0].mode);
    TEST_ASSERT_BITS_HIGH(WmInputConfig::Switch, changed);
    auto &addSwitch = menu.find("Add entry", pcal);
    addSwitch.callback(addSwitch.item, lcsClick);
    TEST_ASSERT_EQUAL_INT16(2, config.switches[1].slot);
    TEST_ASSERT_EQUAL_UINT8(0, field->value);
    auto &entry = menu.find("Entry", pcal);
    entry.callback(entry.item, 1);
    TEST_ASSERT_EQUAL_UINT8(1, field->value);
}
