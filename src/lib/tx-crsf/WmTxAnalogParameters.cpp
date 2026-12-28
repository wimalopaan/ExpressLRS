#include "targets.h"
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)

#include "TXModuleEndpoint.h"
#include "WmAnalog.h"
#ifdef HAS_WM_I2C_INPUTS
#include <stdio.h>
#include "WmI2cInputs.h"
#endif
#if defined(WMESPNOW)
#include "WmTxEspNow.h"
#endif

static folderParameter luaAnalogFolder = {
    {"Analog Inputs / Gauge", CRSF_FOLDER}
};
static commandParameter luaStartCalibration = {
    {"Start calibration", CRSF_COMMAND},
    lcsIdle,
    STR_EMPTYSPACE
};
static int8Parameter luaAnalogDeadband = {
    {"Analog Deadband", CRSF_UINT8},
    5, 1, 100,
    STR_EMPTYSPACE
};
static int8Parameter luaAnalogFilter = {
    {"Analog Filter", CRSF_UINT8},
    90, 1, 100,
    "centi"
};
static int8Parameter luaGaugeMin = {
    {"Gauge min", CRSF_UINT8},
    64, 60, 74,
    "dV"
};
static int8Parameter luaGaugeMax = {
    {"Gauge max", CRSF_UINT8},
    75, 75, 84,
    "dV"
};
static int8Parameter luaGaugeScale = {
    {"Gauge scale", CRSF_UINT8},
    30, 1, 250,
    STR_EMPTYSPACE
};

#ifdef HAS_WM_I2C_INPUTS
namespace
{
folderParameter luaI2cFolder = {{"I2C Status", CRSF_FOLDER}};
struct I2cStatusRow
{
    char name[16];
    stringParameter parameter;
};
I2cStatusRow i2cStatusRows[WmI2cInputs::maxReportedDevices];
uint8_t i2cStatusCount;

const char *i2cStatusText(WmI2cInputs::DeviceState state)
{
    using WmI2cInputs::DeviceState;
    switch (state)
    {
    case DeviceState::Checking: return "Checking";
    case DeviceState::Online: return "OK";
    case DeviceState::NoResponse: return "No response";
    case DeviceState::Lost: return "Lost";
    case DeviceState::Inactive: return "Local inputs inactive";
    case DeviceState::NoBus: return "No I2C bus";
    }
    return "";
}
}

void TXModuleEndpoint::refreshWmI2cStatus(uint8_t parameterId)
{
    for (uint8_t i = 0; i < i2cStatusCount; ++i)
    {
        auto &parameter = i2cStatusRows[i].parameter;
        if (parameter.common.id != parameterId)
            continue;
        WmI2cInputs::DeviceStatus device;
        if (WmI2cInputs::deviceStatus(i, device))
            parameter.value = i2cStatusText(device.state);
        break;
    }
}
#endif

void TXModuleEndpoint::registerWmAnalogParameters()
{
    registerParameter(&luaAnalogFolder);
    registerParameter(&luaStartCalibration, [&](propertiesCommon* const item, const uint8_t arg) {
        commandParameter* const cmd = (commandParameter *)item;
        const commandStep_e step = (commandStep_e)arg;
#if defined(WMESPNOW)
        const auto source = WmTxEspNow::startup.source.load();
        if ((step == lcsClick || step == lcsConfirmed) &&
            source != WmTxBridge::StartupSource::Unrestricted &&
            (source != WmTxBridge::StartupSource::Analog || !WmTxEspNow::analogReady.load()))
        {
            sendCommandResponse(cmd, lcsIdle, "Analog input inactive");
            return;
        }
#endif
        switch(step) {
        case lcsClick:
            sendCommandResponse(cmd, lcsAskConfirm, "Start calibration?");
            break;
        case lcsConfirmed:
            sendCommandResponse(cmd, lcsExecuting, "Move sources");
            startInputCalibration();
            break;
        case lcsCancel:
            sendCommandResponse(cmd, lcsIdle, STR_EMPTYSPACE);
            break;
        case lcsQuery:
            if (isInputCalbrationRunning()) {
                sendCommandResponse(cmd, lcsExecuting, "Move sources");
            }
            else {
                sendCommandResponse(cmd, lcsIdle, "Finished calibrating");
            }
            break;
        default:
            break;
        }
    }, luaAnalogFolder.common.id);
    registerParameter(&luaAnalogDeadband, [this](propertiesCommon *item, uint16_t arg) {
        luaAnalogDeadband.properties.u.value = arg;
        setAnalogDeadband(arg);
    }, luaAnalogFolder.common.id);
    registerParameter(&luaAnalogFilter, [this](propertiesCommon *item, uint16_t arg) {
        luaAnalogFilter.properties.u.value = arg;
        setAnalogFilter(arg);
    }, luaAnalogFolder.common.id);
    registerParameter(&luaGaugeMin, [this](propertiesCommon *item, uint16_t arg) {
        luaGaugeMin.properties.u.value = arg;
        setGaugeMin(arg * 100);
    }, luaAnalogFolder.common.id);
    registerParameter(&luaGaugeMax, [this](propertiesCommon *item, uint16_t arg) {
        luaGaugeMax.properties.u.value = arg;
        setGaugeMax(arg * 100);
    }, luaAnalogFolder.common.id);
    registerParameter(&luaGaugeScale, [this](propertiesCommon *item, uint16_t arg) {
        luaGaugeScale.properties.u.value = arg;
        setGaugeScale(arg * 4);
    }, luaAnalogFolder.common.id);
#ifdef HAS_WM_I2C_INPUTS
    WmI2cInputs::DeviceStatus device;
    i2cStatusCount = 0;
    if (WmI2cInputs::deviceStatus(0, device))
    {
        registerParameter(&luaI2cFolder, nullptr, luaAnalogFolder.common.id);
        do {
            auto &row = i2cStatusRows[i2cStatusCount];
            snprintf(row.name, sizeof(row.name), "%s 0x%02X",
                     device.type == WmI2cInputs::DeviceType::Ads1015 ? "ADS1015" : "PCAL",
                     unsigned(device.address));
            row.parameter = {{row.name, CRSF_INFO}, i2cStatusText(device.state)};
            registerParameter(&row.parameter, nullptr, luaI2cFolder.common.id);
            ++i2cStatusCount;
        } while (i2cStatusCount < WmI2cInputs::maxReportedDevices &&
                 WmI2cInputs::deviceStatus(i2cStatusCount, device));
    }
#endif
}
#endif
