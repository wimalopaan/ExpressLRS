#include "targets.h"
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)

#include "TXModuleEndpoint.h"
#include "WmAnalog.h"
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
}
#endif
