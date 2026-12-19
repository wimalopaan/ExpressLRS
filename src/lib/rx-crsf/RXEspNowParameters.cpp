#if defined(TARGET_RX) && defined(WMEXTENSION) && defined(WMESPNOW) && !defined(UNIT_TEST)

#include "RXEndpoint.h"
#include "RxRadioMode.h"
#include "config.h"
#include "../../src/rx_espnow.h"

#include <cstdio>

namespace
{
#if defined(WMESPNOW_SLAVE)
constexpr uint8_t MaxNameLength = ELRSOPTS_DEVICENAME_SIZE - (sizeof(" Slave") - 1);
#else
constexpr uint8_t MaxNameLength = ELRSOPTS_DEVICENAME_SIZE;
#endif
char baseName[MaxNameLength + 1]{};
#if defined(WMESPNOW_SLAVE)
char channelText[4]{};
#endif

folderParameter folder{{"ESP-NOW", CRSF_FOLDER}};
editableStringParameter deviceName{{"Device Name", CRSF_STRING}, baseName, MaxNameLength, [](const char *name) {
    if (!config.SetEspNowName(name))
        return false;
    std::snprintf(baseName, sizeof(baseName), "%s", name);
    return true;
}};
int8Parameter channel{{"Wi-Fi Channel", CRSF_UINT8},
                      {{EspNowSettings::DefaultChannel, EspNowSettings::MinChannel, EspNowSettings::MaxChannel}}, ""};
stringParameter slaveChannel{{"Wi-Fi Channel", CRSF_INFO}, "Searching"};
int8Parameter power{{"TX Power Limit", CRSF_UINT8},
                    {{EspNowSettings::DefaultTxDbm, EspNowSettings::MinTxDbm, EspNowSettings::MaxTxDbm}}, "dBm"};
stringParameter pending{{"Changes", CRSF_INFO}, "Apply on reboot"};
commandParameter useDefaults{{"Use Build Defaults", CRSF_COMMAND}, lcsIdle, ""};
}

void RXEndpoint::registerEspNowParameters()
{
    registerParameter(&folder);
    registerParameter(&deviceName, nullptr, folder.common.id);
    if (isEspNowSlaveMode())
        registerParameter(&slaveChannel, nullptr, folder.common.id);
    else
    {
        setUint8Value(&channel, config.GetEspNowSettings().configuredChannel());
        registerParameter(&channel, [](propertiesCommon *, uint8_t value) {
            if (!isEspNowSlaveMode())
            {
                config.SetEspNowChannel(value);
                setUint8Value(&channel, value);
            }
        }, folder.common.id);
    }
    setUint8Value(&power, config.GetEspNowSettings().configuredPower());
    registerParameter(&power, [](propertiesCommon *, uint8_t value) {
        config.SetEspNowPower(value);
        setUint8Value(&power, value);
    }, folder.common.id);
    registerParameter(&pending, nullptr, folder.common.id);
    registerParameter(&useDefaults, [this](propertiesCommon *, uint8_t step) {
        if (step == lcsClick)
            sendCommandResponse(&useDefaults, lcsAskConfirm, "Restore build defaults?");
        else if (step == lcsConfirmed && useDefaults.step == lcsAskConfirm)
        {
            config.SetEspNowName("");
            baseName[0] = '\0';
            if (!isEspNowSlaveMode())
                config.SetEspNowChannel(0);
            config.SetEspNowPower(0);
            setUint8Value(&channel, EspNowSettings::DefaultChannel);
            setUint8Value(&power, EspNowSettings::DefaultTxDbm);
            sendCommandResponse(&useDefaults, lcsIdle, "Reboot to apply");
        }
        else
            sendCommandResponse(&useDefaults, lcsIdle, "");
    }, folder.common.id);
    std::snprintf(baseName, sizeof(baseName), "%.*s", MaxNameLength, config.GetEspNowSettings().name);
    refreshEspNowChannel();
}

void RXEndpoint::refreshEspNowChannel()
{
#if defined(WMESPNOW_SLAVE)
    if (isEspNowSlaveMode())
    {
        const uint8_t active = espNow.activeChannel();
        if (active)
        {
            std::snprintf(channelText, sizeof(channelText), "%u", active);
            setStringValue(&slaveChannel, channelText);
        }
        else
            setStringValue(&slaveChannel, "Searching");
        return;
    }
#endif
    const uint16_t range = espNow.channelRange();
    if (range)
    {
        channel.properties.u.min = range >> 8;
        channel.properties.u.max = range & 0xff;
    }
}

#endif
