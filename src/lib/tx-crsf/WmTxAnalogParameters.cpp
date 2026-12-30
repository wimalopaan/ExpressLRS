#include "targets.h"
#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)

#include "TXModuleEndpoint.h"
#include "WmAnalog.h"
#include "WmAnalogArming.h"
#include "config.h"
#ifdef HAS_WM_I2C_INPUTS
#include <stdio.h>
#include "WmI2cInputs.h"
#ifdef WM_I2C_DIAGNOSTICS
#include "WmI2cDiagnostics.h"
#endif
#endif
#if defined(WMESPNOW)
#include "WmTxEspNow.h"
#endif

static folderParameter luaAnalogFolder = {
    {"Analog Inputs / Gauge", CRSF_FOLDER}
};
static stringParameter luaAnalogError = {
    {"Analog error", CRSF_INFO}, "ADC2 conflicts WiFi; RF off"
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
static selectionParameter luaAutoArm = {
    {"Auto-Arm", CRSF_TEXT_SELECTION}, 1, "Always;Remote", STR_EMPTYSPACE
};
static folderParameter luaRemoteLossFolder = {{"Remote loss", CRSF_FOLDER}};
static int8Parameter luaRemoteLossChannel = {
    {"Channel", CRSF_UINT8}, 1, 1, WM_TX_FALLBACK_CHANNELS, STR_EMPTYSPACE
};
static int16Parameter luaRemoteLossValue = {
    {"Fallback", CRSF_UINT16},
    {{htobe16(CRSF_CHANNEL_VALUE_MID), htobe16(CRSF_CHANNEL_VALUE_STD_MIN), htobe16(CRSF_CHANNEL_VALUE_STD_MAX)}},
    STR_EMPTYSPACE
};

void refreshWmSafetyParameters()
{
    luaAutoArm.value = config.GetAutoArm() ? 0 : 1;
    const uint8_t channel = luaRemoteLossChannel.properties.u.value;
    if (channel >= 1 && channel <= WM_TX_FALLBACK_CHANNELS)
        luaRemoteLossValue.properties.u.value = htobe16(config.GetRemoteLossFallback(channel - 1));
}

static bool canEditSafetySettings()
{
    const uint32_t now = millis();
    return !WmAnalogArming::activeArmed(now) ||
           (config.GetAutoArm() && WmAnalogArming::remoteDisarmed(now));
}

#ifdef HAS_WM_I2C_INPUTS
namespace
{
folderParameter luaI2cFolder = {{"I2C Status", CRSF_FOLDER}};
commandParameter luaI2cScan = {{"I2C scan", CRSF_COMMAND}, lcsIdle, STR_EMPTYSPACE};
char i2cScanValue[128] = "Not scanned";
stringParameter luaI2cScanResult = {{"ACK addresses", CRSF_INFO}, i2cScanValue};
struct I2cStatusRow
{
    char name[16];
    char value[80];
    stringParameter parameter;
};
I2cStatusRow i2cStatusRows[WmI2cInputs::maxReportedDevices];
uint8_t i2cStatusCount;

#ifdef WM_I2C_DIAGNOSTICS
char i2cDiagValue[96] = "";
stringParameter luaI2cDiag = {{"I2C/UART diag", CRSF_INFO}, i2cDiagValue};
char i2cSlowValue[96] = "";
stringParameter luaI2cSlow = {{"I2C slowest", CRSF_INFO}, i2cSlowValue};
#endif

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

void formatI2cStatus(I2cStatusRow &row, const WmI2cInputs::DeviceStatus &device)
{
    size_t used = snprintf(row.value, sizeof(row.value), "%s", i2cStatusText(device.state));
    if (device.type == WmI2cInputs::DeviceType::Pcal8)
    {
        for (uint8_t pin = 0; pin < 8 && used < sizeof(row.value); ++pin)
        {
            const uint8_t bit = 1U << pin;
            if (!(device.switchMask & bit))
                continue;
            const bool fallback = device.fallbackMask & bit;
            const char value = device.fallbackConflictMask & bit ? '?' : char('0' + device.switchValues[pin]);
            used += snprintf(row.value + used, sizeof(row.value) - used, " P%u:%s%c",
                             unsigned(pin), fallback ? "F" : "", value);
        }
    }
}

void formatI2cScan(const WmI2cInputs::ScanStatus &scan)
{
    using namespace WmI2cInputs;
    size_t used;
    switch (scan.state)
    {
    case ScanState::NotRun:
        snprintf(i2cScanValue, sizeof(i2cScanValue), "Not scanned");
        return;
    case ScanState::Running:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "Scanning %u/%u ACK:",
                        unsigned(scan.checked), unsigned(scanAddressCount));
        break;
    case ScanState::Complete:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "Complete ACK:");
        break;
    case ScanState::Error:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "Error %u @%02X partial ACK:",
                        unsigned(scan.errorCode), unsigned(scan.errorAddress));
        break;
    case ScanState::NoBus:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "No I2C bus partial ACK:");
        break;
    case ScanState::Inactive:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "Inactive partial ACK:");
        break;
    case ScanState::Armed:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "Disarm first partial ACK:");
        break;
    case ScanState::Canceled:
        used = snprintf(i2cScanValue, sizeof(i2cScanValue), "Canceled partial ACK:");
        break;
    default:
        return;
    }
    if (!scan.acknowledged && used < sizeof(i2cScanValue))
        snprintf(i2cScanValue + used, sizeof(i2cScanValue) - used, " none");
    for (uint8_t i = 0; i < scanAddressCount && used < sizeof(i2cScanValue); ++i)
        if (scan.acknowledged & (1UL << i))
            used += snprintf(i2cScanValue + used, sizeof(i2cScanValue) - used, " %02X", unsigned(scanAddress(i)));
}
}

void TXModuleEndpoint::refreshWmI2cStatus(uint8_t parameterId)
{
    if (parameterId == luaI2cScanResult.common.id)
    {
        formatI2cScan(WmI2cInputs::scanStatus());
        return;
    }
#ifdef WM_I2C_DIAGNOSTICS
    if (parameterId == luaI2cDiag.common.id)
    {
        const auto &c = WmI2cDiagnostics::counters();
        snprintf(i2cDiagValue, sizeof(i2cDiagValue), "us:%lu err:%lu crc:%lu wdt:%lu rx:%lu",
                 (unsigned long)c.i2cMaxUs, (unsigned long)c.i2cErrors,
                 (unsigned long)c.uartCrcErrors, (unsigned long)c.uartWatchdogs,
                 (unsigned long)c.uartMaxPending);
        return;
    }
    if (parameterId == luaI2cSlow.common.id)
    {
        const auto &t = WmI2cDiagnostics::counters().slowest;
        if (!t.operation)
            snprintf(i2cSlowValue, sizeof(i2cSlowValue), "No transaction");
        else
            snprintf(i2cSlowValue, sizeof(i2cSlowValue),
                     "us:%lu %c a:%02X reg:%02X tx:%u rx:%d/%u",
                     (unsigned long)t.elapsedUs, t.operation, unsigned(t.address), unsigned(t.reg),
                     unsigned(t.txResult), int(t.received), unsigned(t.expected));
        return;
    }
#endif
    for (uint8_t i = 0; i < i2cStatusCount; ++i)
    {
        auto &row = i2cStatusRows[i];
        auto &parameter = row.parameter;
        if (parameter.common.id != parameterId)
            continue;
        WmI2cInputs::DeviceStatus device;
        if (WmI2cInputs::deviceStatus(i, device))
            formatI2cStatus(row, device);
        break;
    }
}
#endif

void TXModuleEndpoint::registerWmAnalogParameters()
{
    registerParameter(&luaAnalogFolder);
    if (!WmAnalog::rfAllowed())
        registerParameter(&luaAnalogError, nullptr, luaAnalogFolder.common.id);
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
        if ((step == lcsClick || step == lcsConfirmed) && WmAnalogArming::activeArmed(millis()))
        {
            sendCommandResponse(cmd, lcsIdle, "Disarm active CRSF input");
            return;
        }
        if ((step == lcsClick || step == lcsConfirmed) &&
            (!WmAnalog::ready() || InBindingMode || connectionState >= wifiUpdate))
        {
            sendCommandResponse(cmd, lcsIdle, "Calibration unavailable");
            return;
        }
        switch(step) {
        case lcsClick:
            sendCommandResponse(cmd, lcsAskConfirm, "Start calibration?");
            break;
        case lcsConfirmed:
            startInputCalibration();
            if (isInputCalbrationRunning())
                sendCommandResponse(cmd, lcsExecuting, "Move sources");
            else
                sendCommandResponse(cmd, lcsIdle, "Calibration unavailable");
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
    registerWmInputConfigParameters(luaAnalogFolder.common.id);
#ifdef HAS_WM_I2C_INPUTS
    WmI2cInputs::DeviceStatus device;
    i2cStatusCount = 0;
    registerParameter(&luaI2cFolder, nullptr, luaAnalogFolder.common.id);
    if (WmI2cInputs::deviceStatus(0, device)) {
        do {
            auto &row = i2cStatusRows[i2cStatusCount];
            snprintf(row.name, sizeof(row.name), "%s 0x%02X",
                     device.type == WmI2cInputs::DeviceType::Ads1015 ? "ADS1015" : "PCAL",
                     unsigned(device.address));
            formatI2cStatus(row, device);
            row.parameter = {{row.name, CRSF_INFO}, row.value};
            registerParameter(&row.parameter, nullptr, luaI2cFolder.common.id);
            ++i2cStatusCount;
        } while (i2cStatusCount < WmI2cInputs::maxReportedDevices &&
                 WmI2cInputs::deviceStatus(i2cStatusCount, device));
    }
    registerParameter(&luaI2cScan, [this](propertiesCommon *item, uint8_t arg) {
        auto *cmd = (commandParameter *)item;
        if (arg == lcsClick && WmI2cInputs::scanStatus().state != WmI2cInputs::ScanState::Running)
            WmI2cInputs::startScan();
        else if (arg == lcsCancel)
            WmI2cInputs::cancelScan();
        const auto state = WmI2cInputs::scanStatus().state;
        const char *message = state == WmI2cInputs::ScanState::Running ? "Scanning..." :
                              state == WmI2cInputs::ScanState::NoBus ? "No I2C bus" :
                              state == WmI2cInputs::ScanState::Inactive ? "Inputs inactive" :
                              state == WmI2cInputs::ScanState::Armed ? "Disarm active CRSF input" :
                              state == WmI2cInputs::ScanState::Error ? "Scan failed; see ACK addresses" :
                              state == WmI2cInputs::ScanState::Complete ? "See ACK addresses" : "";
        sendCommandResponse(cmd, state == WmI2cInputs::ScanState::Running ? lcsExecuting : lcsIdle, message);
    }, luaI2cFolder.common.id);
    registerParameter(&luaI2cScanResult, nullptr, luaI2cFolder.common.id);
#ifdef WM_I2C_DIAGNOSTICS
    registerParameter(&luaI2cDiag, nullptr, luaI2cFolder.common.id);
    registerParameter(&luaI2cSlow, nullptr, luaI2cFolder.common.id);
#endif
#endif
    luaAutoArm.value = config.GetAutoArm() ? 0 : 1;
    luaRemoteLossChannel.properties.u.value = 1;
    luaRemoteLossValue.properties.u.value = htobe16(config.GetRemoteLossFallback(0));
    registerParameter(&luaAutoArm, [](propertiesCommon *, int32_t arg) {
        if (arg < 0 || arg > 1 || !canEditSafetySettings())
            return;
        config.SetAutoArm(arg == 0);
        WmAnalogArming::setPolicy(arg == 0 ? WmAnalogArming::Policy::Always :
                                           WmAnalogArming::Policy::Remote);
        luaAutoArm.value = arg;
    }, luaAnalogFolder.common.id);
    registerParameter(&luaRemoteLossFolder, nullptr, luaAnalogFolder.common.id);
    registerParameter(&luaRemoteLossChannel, [](propertiesCommon *, int32_t arg) {
        if (arg < 1 || arg > WM_TX_FALLBACK_CHANNELS)
            return;
        luaRemoteLossChannel.properties.u.value = arg;
        luaRemoteLossValue.properties.u.value = htobe16(config.GetRemoteLossFallback(arg - 1));
    }, luaRemoteLossFolder.common.id);
    registerParameter(&luaRemoteLossValue, [](propertiesCommon *, int32_t arg) {
        if (arg < CRSF_CHANNEL_VALUE_STD_MIN || arg > CRSF_CHANNEL_VALUE_STD_MAX ||
            !canEditSafetySettings())
            return;
        config.SetRemoteLossFallback(luaRemoteLossChannel.properties.u.value - 1, arg);
        WmAnalog::setRemoteFallback(luaRemoteLossChannel.properties.u.value - 1, arg);
        luaRemoteLossValue.properties.u.value = htobe16(arg);
    }, luaRemoteLossFolder.common.id);
}
#endif
