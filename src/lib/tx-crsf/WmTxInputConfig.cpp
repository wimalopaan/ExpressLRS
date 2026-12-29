#include "targets.h"
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)

#include "TXModuleEndpoint.h"
#include "WmInputConfig.h"
#include "rxtx_intf.h"

namespace
{
using namespace WmInputConfig;
folderParameter setupFolder = {{"Input setup", CRSF_FOLDER}};
stringParameter setupStatus = {{"Changes", CRSF_INFO}, "No changes"};
folderParameter gpioFolder = {{"GPIO inputs", CRSF_FOLDER}};
int8Parameter gpioIndex = {{"Entry", CRSF_UINT8}, 1, 1, 1, ""};
int8Parameter gpioPin = {{"GPIO", CRSF_INT8}, 255, 255, 63, ""};
commandParameter gpioAdd = {{"Add entry", CRSF_COMMAND}, lcsIdle, ""};
commandParameter gpioDelete = {{"Delete entry", CRSF_COMMAND}, lcsIdle, ""};
#ifdef WMI2C_ADS1015
folderParameter adsFolder = {{"ADS1015 inputs", CRSF_FOLDER}};
int8Parameter adsIndex = {{"Entry", CRSF_UINT8}, 1, 1, 1, ""};
int8Parameter adsAddress = {{"Address (dec)", CRSF_UINT8}, 72, 0, 127, ""};
int8Parameter adsPin = {{"Input", CRSF_UINT8}, 0, 0, 3, ""};
int16Parameter adsFallback = {{"Fallback", CRSF_UINT16}, {{htobe16(992), htobe16(172), htobe16(1811)}}, ""};
commandParameter adsAdd = {{"Add entry", CRSF_COMMAND}, lcsIdle, ""};
commandParameter adsDelete = {{"Delete entry", CRSF_COMMAND}, lcsIdle, ""};
#endif
#ifdef WMI2C_PCAL8
folderParameter switchFolder = {{"PCAL switches", CRSF_FOLDER}};
int8Parameter switchIndex = {{"Entry", CRSF_UINT8}, 1, 1, 1, ""};
int8Parameter switchAddress = {{"PCAL Address", CRSF_UINT8}, 32, 0, 127, ""};
int8Parameter switchPin = {{"PCAL Input", CRSF_UINT8}, 0, 0, 7, ""};
int8Parameter switchGroup = {{"MultiSwitch Address", CRSF_UINT8}, 1, 0, 255, ""};
int8Parameter switchSlot = {{"Output", CRSF_UINT8}, 1, 1, 8, ""};
selectionParameter switchMode = {{"Output mode", CRSF_TEXT_SELECTION}, 0, "One output;Two outputs", ""};
int8Parameter switchFallback = {{"Fallback", CRSF_UINT8}, 0, 0, 2, ""};
commandParameter switchAdd = {{"Add entry", CRSF_COMMAND}, lcsIdle, ""};
commandParameter switchDelete = {{"Delete entry", CRSF_COMMAND}, lcsIdle, ""};
#endif
int8Parameter busSda = {{"I2C SDA", CRSF_INT8}, 255, 255, 63, ""};
int8Parameter busScl = {{"I2C SCL", CRSF_INT8}, 255, 255, 63, ""};
commandParameter setupSave = {{"Save and reboot", CRSF_COMMAND}, lcsIdle, ""};
commandParameter setupDiscard = {{"Discard changes", CRSF_COMMAND}, lcsIdle, ""};

void refreshIndex(int8Parameter &parameter, uint8_t count, uint8_t capacity)
{
    parameter.properties.u.max = count < capacity ? count + 1 : capacity;
    if (parameter.properties.u.value < 1 || parameter.properties.u.value > parameter.properties.u.max)
        parameter.properties.u.value = parameter.properties.u.max;
}

void refreshSetup()
{
    setupStatus.value = !ready() ? "Invalid hardware layout" : dirty() ? "Unsaved" : "No changes";
    if (!ready())
        return;
    const auto &config = staged();
    refreshIndex(gpioIndex, config.gpioCount, maxAnalogInputs);
    const uint8_t gpio = gpioIndex.properties.u.value - 1;
    gpioPin.properties.s.value = gpio < config.gpioCount ? config.gpio[gpio] : -1;
#ifdef WMI2C_ADS1015
    refreshIndex(adsIndex, config.adsCount, maxAnalogInputs);
    const uint8_t ads = adsIndex.properties.u.value - 1;
    const AdsInput a = ads < config.adsCount ? config.ads[ads] : AdsInput{72, 0, 992};
    adsAddress.properties.u.value = a.address;
    adsPin.properties.u.value = a.input;
    adsFallback.properties.u.value = htobe16(a.fallback);
#endif
#ifdef WMI2C_PCAL8
    refreshIndex(switchIndex, config.switchCount, maxSwitchInputs);
    const uint8_t sw = switchIndex.properties.u.value - 1;
    const SwitchInput s = sw < config.switchCount ? config.switches[sw] : SwitchInput{32, 0, 1, 0, 0};
    switchAddress.properties.u.value = s.address;
    switchPin.properties.u.value = s.input;
    switchGroup.properties.u.value = s.group;
    switchSlot.properties.u.value = s.slot + 1;
    switchMode.value = s.mode;
    switchFallback.properties.u.value = s.fallback;
#endif
    busSda.properties.s.value = config.sda;
    busScl.properties.s.value = config.scl;
}

#ifdef WMI2C_ADS1015
AdsInput *selectedAds()
{
    if (!ready())
        return nullptr;
    auto &config = staged();
    const uint8_t index = adsIndex.properties.u.value - 1;
    if (index == config.adsCount && index < maxAnalogInputs)
        config.ads[config.adsCount++] = {72, 0, 992};
    return index < config.adsCount ? &config.ads[index] : nullptr;
}
#endif
#ifdef WMI2C_PCAL8
SwitchInput newSwitch(const Config &config)
{
    for (uint16_t g = 1; g <= 256; ++g)
        for (uint8_t slot = 0; slot < 8; ++slot)
        {
            bool used = false;
            for (uint8_t i = 0; i < config.switchCount; ++i)
                used |= config.switches[i].group == (g & 0xff) &&
                        (switchSlotMask(config.switches[i].slot, config.switches[i].mode) &
                         switchSlotMask(slot, SingleOutput));
            if (!used)
                return {32, 0, int16_t(g & 0xff), slot, 0};
        }
    return {32, 0, 1, 0, 0};
}

SwitchInput *selectedSwitch()
{
    if (!ready())
        return nullptr;
    auto &config = staged();
    const uint8_t index = switchIndex.properties.u.value - 1;
    if (index == config.switchCount && index < maxSwitchInputs)
    {
        config.switches[config.switchCount] = newSwitch(config);
        ++config.switchCount;
    }
    return index < config.switchCount ? &config.switches[index] : nullptr;
}
#endif
}

void TXModuleEndpoint::registerWmInputConfigParameters(uint8_t parent)
{
    WmInputConfig::begin();
    refreshSetup();
    registerParameter(&setupFolder, nullptr, parent);
    registerParameter(&setupStatus, nullptr, setupFolder.common.id);
    registerParameter(&gpioFolder, nullptr, setupFolder.common.id);
    registerParameter(&gpioIndex, [](propertiesCommon *, int32_t arg) {
        gpioIndex.properties.u.value = arg;
        refreshSetup();
    }, gpioFolder.common.id);
    registerParameter(&gpioPin, [](propertiesCommon *, int32_t arg) {
        if (!ready() || arg < 0)
            return;
        auto &config = staged();
        const uint8_t index = gpioIndex.properties.u.value - 1;
        if (index == config.gpioCount && index < maxAnalogInputs)
            ++config.gpioCount;
        if (index < config.gpioCount)
        {
            config.gpio[index] = arg;
            markDirty(Gpio);
            refreshSetup();
        }
    }, gpioFolder.common.id);
    registerParameter(&gpioAdd, [this](propertiesCommon *item, int32_t arg) {
        if (arg != lcsClick)
            return;
        auto *cmd = (commandParameter *)item;
        if (!ready() || staged().gpioCount >= maxAnalogInputs)
            sendCommandResponse(cmd, lcsIdle, "Unavailable or list full");
        else
        {
            auto &config = staged();
            config.gpio[config.gpioCount++] = -1;
            gpioIndex.properties.u.value = config.gpioCount;
            markDirty(Gpio);
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, "Set GPIO");
        }
    }, gpioFolder.common.id);
    registerParameter(&gpioDelete, [this](propertiesCommon *item, int32_t arg) {
        auto *cmd = (commandParameter *)item;
        if (!ready() || gpioIndex.properties.u.value > staged().gpioCount)
            sendCommandResponse(cmd, lcsIdle, "No entry");
        else if (arg == lcsClick)
            sendCommandResponse(cmd, lcsAskConfirm, "Delete and shift channels?");
        else if (arg == lcsConfirmed && cmd->step == lcsAskConfirm)
        {
            auto &config = staged();
            const uint8_t index = gpioIndex.properties.u.value - 1;
            for (uint8_t i = index + 1; i < config.gpioCount; ++i)
                config.gpio[i - 1] = config.gpio[i];
            --config.gpioCount;
            markDirty(Gpio);
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, "Deleted; recalibrate");
        }
        else if (arg == lcsCancel)
            sendCommandResponse(cmd, lcsIdle, "");
    }, gpioFolder.common.id);
#ifdef WMI2C_ADS1015
    registerParameter(&adsFolder, nullptr, setupFolder.common.id);
    registerParameter(&adsIndex, [](propertiesCommon *, int32_t arg) {
        adsIndex.properties.u.value = arg;
        refreshSetup();
    }, adsFolder.common.id);
    registerParameter(&adsAddress, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedAds()) { entry->address = arg; markDirty(Ads); refreshSetup(); }
    }, adsFolder.common.id);
    registerParameter(&adsPin, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedAds()) { entry->input = arg; markDirty(Ads); refreshSetup(); }
    }, adsFolder.common.id);
    registerParameter(&adsFallback, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedAds()) { entry->fallback = arg; markDirty(Ads); refreshSetup(); }
    }, adsFolder.common.id);
    registerParameter(&adsAdd, [this](propertiesCommon *item, int32_t arg) {
        if (arg != lcsClick)
            return;
        auto *cmd = (commandParameter *)item;
        if (!ready() || staged().adsCount >= maxAnalogInputs)
            sendCommandResponse(cmd, lcsIdle, "Unavailable or list full");
        else
        {
            auto &config = staged();
            config.ads[config.adsCount++] = {72, 0, 992};
            adsIndex.properties.u.value = config.adsCount;
            markDirty(Ads);
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, "Added");
        }
    }, adsFolder.common.id);
    registerParameter(&adsDelete, [this](propertiesCommon *item, int32_t arg) {
        auto *cmd = (commandParameter *)item;
        if (!ready() || adsIndex.properties.u.value > staged().adsCount)
            sendCommandResponse(cmd, lcsIdle, "No entry");
        else if (arg == lcsClick)
            sendCommandResponse(cmd, lcsAskConfirm, "Delete and shift channels?");
        else if (arg == lcsConfirmed && cmd->step == lcsAskConfirm)
        {
            auto &config = staged();
            const uint8_t index = adsIndex.properties.u.value - 1;
            for (uint8_t i = index + 1; i < config.adsCount; ++i)
                config.ads[i - 1] = config.ads[i];
            --config.adsCount;
            markDirty(Ads);
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, "Deleted; recalibrate");
        }
        else if (arg == lcsCancel)
            sendCommandResponse(cmd, lcsIdle, "");
    }, adsFolder.common.id);
#endif
#ifdef WMI2C_PCAL8
    registerParameter(&switchFolder, nullptr, setupFolder.common.id);
    registerParameter(&switchIndex, [](propertiesCommon *, int32_t arg) {
        switchIndex.properties.u.value = arg;
        refreshSetup();
    }, switchFolder.common.id);
    registerParameter(&switchAddress, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedSwitch()) { entry->address = arg; markDirty(Switch); refreshSetup(); }
    }, switchFolder.common.id);
    registerParameter(&switchPin, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedSwitch()) { entry->input = arg; markDirty(Switch); refreshSetup(); }
    }, switchFolder.common.id);
    registerParameter(&switchGroup, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedSwitch()) { entry->group = arg; markDirty(Switch); refreshSetup(); }
    }, switchFolder.common.id);
    registerParameter(&switchSlot, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedSwitch()) { entry->slot = arg - 1; markDirty(Switch); refreshSetup(); }
    }, switchFolder.common.id);
    registerParameter(&switchMode, [](propertiesCommon *, int32_t arg) {
        if (arg < SingleOutput || arg > TwoOutputs) return;
        if (auto *entry = selectedSwitch()) { entry->mode = arg; markDirty(Switch); refreshSetup(); }
    }, switchFolder.common.id);
    registerParameter(&switchFallback, [](propertiesCommon *, int32_t arg) {
        if (auto *entry = selectedSwitch()) { entry->fallback = arg; markDirty(Switch); refreshSetup(); }
    }, switchFolder.common.id);
    registerParameter(&switchAdd, [this](propertiesCommon *item, int32_t arg) {
        if (arg != lcsClick)
            return;
        auto *cmd = (commandParameter *)item;
        if (!ready() || staged().switchCount >= maxSwitchInputs)
            sendCommandResponse(cmd, lcsIdle, "Unavailable or list full");
        else
        {
            auto &config = staged();
            config.switches[config.switchCount] = newSwitch(config);
            ++config.switchCount;
            switchIndex.properties.u.value = config.switchCount;
            markDirty(Switch);
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, "Added");
        }
    }, switchFolder.common.id);
    registerParameter(&switchDelete, [this](propertiesCommon *item, int32_t arg) {
        auto *cmd = (commandParameter *)item;
        if (!ready() || switchIndex.properties.u.value > staged().switchCount)
            sendCommandResponse(cmd, lcsIdle, "No entry");
        else if (arg == lcsClick)
            sendCommandResponse(cmd, lcsAskConfirm, "Delete switch entry?");
        else if (arg == lcsConfirmed && cmd->step == lcsAskConfirm)
        {
            auto &config = staged();
            const uint8_t index = switchIndex.properties.u.value - 1;
            for (uint8_t i = index + 1; i < config.switchCount; ++i)
                config.switches[i - 1] = config.switches[i];
            --config.switchCount;
            markDirty(Switch);
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, "Deleted");
        }
        else if (arg == lcsCancel)
            sendCommandResponse(cmd, lcsIdle, "");
    }, switchFolder.common.id);
#endif
    registerParameter(&busSda, [](propertiesCommon *, int32_t arg) {
        if (ready()) { staged().sda = arg; markDirty(Bus); refreshSetup(); }
    }, setupFolder.common.id);
    registerParameter(&busScl, [](propertiesCommon *, int32_t arg) {
        if (ready()) { staged().scl = arg; markDirty(Bus); refreshSetup(); }
    }, setupFolder.common.id);
    registerParameter(&setupDiscard, [this](propertiesCommon *item, int32_t arg) {
        auto *cmd = (commandParameter *)item;
        if (arg == lcsClick)
            sendCommandResponse(cmd, lcsAskConfirm, "Discard unsaved changes?");
        else if (arg == lcsConfirmed && cmd->step == lcsAskConfirm)
        {
            const bool ok = WmInputConfig::begin();
            gpioIndex.properties.u.value = 1;
#ifdef WMI2C_ADS1015
            adsIndex.properties.u.value = 1;
#endif
#ifdef WMI2C_PCAL8
            switchIndex.properties.u.value = 1;
#endif
            refreshSetup();
            sendCommandResponse(cmd, lcsIdle, ok ? "Discarded" : "Invalid hardware layout");
        }
        else if (arg == lcsCancel)
            sendCommandResponse(cmd, lcsIdle, "");
    }, setupFolder.common.id);
    registerParameter(&setupSave, [this](propertiesCommon *item, int32_t arg) {
        auto *cmd = (commandParameter *)item;
        if (arg == lcsClick)
            sendCommandResponse(cmd, lcsAskConfirm, "Save? Recalibrate channels!");
        else if (arg == lcsConfirmed && cmd->step == lcsAskConfirm)
        {
            if (const char *error = WmInputConfig::save())
                sendCommandResponse(cmd, lcsIdle, error);
            else
            {
                refreshSetup();
                sendCommandResponse(cmd, lcsIdle, "Saved; reboot if disarmed");
                scheduleRebootTimeIfDisarmed(750);
            }
        }
        else if (arg == lcsCancel)
            sendCommandResponse(cmd, lcsIdle, "");
    }, setupFolder.common.id);
}
#endif
