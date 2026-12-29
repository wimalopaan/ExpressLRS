#pragma once

#include "CRSFEndpoint.h"
#include "deferred.h"
#include "options.h"
#include "WmFeatureInfo.h"
#include "WmTxBridgeSettings.h"

class WmTxBridgeEndpoint final : public CRSFEndpoint
{
public:
    WmTxBridgeEndpoint() : CRSFEndpoint(CRSF_ADDRESS_ESPNOW_BRIDGE) {}

    void begin(void (*startWifi)(), uint8_t configuredPower, bool (*savePower)(uint8_t))
    {
        registerParameter(&linkStatus);
        registerParameter(&wifiCommand, [this, startWifi](propertiesCommon *, uint8_t step) {
            switch (step)
            {
            case lcsClick:
                ++wifiRequest;
                sendCommandResponse(&wifiCommand, lcsAskConfirm, "Start WiFi? Control link will stop.");
                break;
            case lcsConfirmed:
                if (wifiCommand.step == lcsAskConfirm)
                {
                    sendCommandResponse(&wifiCommand, lcsExecuting, "Starting WiFi...");
                    const uint32_t request = wifiRequest;
                    deferExecutionMillis(500, [this, startWifi, request] {
                        if (request == wifiRequest)
                            startWifi();
                    });
                }
                break;
            case lcsCancel:
                ++wifiRequest;
                sendCommandResponse(&wifiCommand, lcsIdle, "");
                break;
            case lcsQuery:
                sendCommandResponse(&wifiCommand, wifiCommand.step, wifiCommand.info);
                break;
            }
        });
        setUint8Value(&power, configuredPower);
        registerParameter(&power, [this, savePower](propertiesCommon *, uint8_t value) {
            if (savePower(value))
            {
                setUint8Value(&power, value);
                setStringValue(&pending, "Apply on reboot");
            }
            else
                setStringValue(&pending, "Save failed");
        });
        registerParameter(&pending);
        registerParameter(&firmwareVersion);
        registerParameter(&wmInfo.version);
        registerParameter(&wmInfo.features);
    }

    bool process(const crsf_header_t *message, const bool connected)
    {
        if (message->type < CRSF_FRAMETYPE_DEVICE_PING ||
            message->frame_size < CRSF_EXT_FRAME_SIZE(0))
            return false;

        const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
        const bool addressed = extended->dest_addr == getDeviceId();
        if (addressed || (extended->dest_addr == CRSF_ADDRESS_BROADCAST &&
                          message->type == CRSF_FRAMETYPE_DEVICE_PING))
        {
            setStringValue(&linkStatus, connected ? "Connected" : "Searching");
            handleMessage(message);
        }
        return addressed;
    }

    void handleMessage(const crsf_header_t *message) override
    {
        const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
        if (message->type == CRSF_FRAMETYPE_DEVICE_PING)
            parameterUpdateReq(extended->orig_addr, message->type, 0, nullptr, 0);
        else if ((message->type == CRSF_FRAMETYPE_PARAMETER_READ ||
                  message->type == CRSF_FRAMETYPE_PARAMETER_WRITE) &&
                 message->frame_size >= CRSF_EXT_FRAME_SIZE(1))
            parameterUpdateReq(extended->orig_addr, message->type, extended->payload[0],
                               extended->payload + 1, message->frame_size - CRSF_EXT_FRAME_SIZE(1));
    }

private:
    stringParameter linkStatus{{"Link", CRSF_INFO}, "Searching"};
    stringParameter firmwareVersion{{version, CRSF_INFO}, commit};
    commandParameter wifiCommand{{"Enable WiFi", CRSF_COMMAND}, lcsIdle, ""};
    int8Parameter power{{"TX Power Limit", CRSF_UINT8},
                        {{WmTxBridgeSettings::DefaultTxDbm, WmTxBridgeSettings::MinTxDbm,
                          WmTxBridgeSettings::MaxTxDbm}}, "dBm"};
    stringParameter pending{{"Changes", CRSF_INFO}, "Apply on reboot"};
    WmFeatureInfo wmInfo{WmFeatures::Mask};
    uint32_t wifiRequest = 0;
};
