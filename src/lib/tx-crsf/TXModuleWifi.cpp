#include "TXModuleEndpoint.h"

#include "CRSFHandset.h"
#include "devWIFI.h"
#include "rxtx_intf.h"
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include "WmAnalogWifi.h"
#endif

commandParameter luaWebUpdate = {
    {"Enable WiFi", CRSF_COMMAND},
    lcsIdle,
    STR_EMPTYSPACE
};

#if defined(PLATFORM_ESP32)
commandParameter luaBLEJoystick = {
    {"BLE Joystick", CRSF_COMMAND},
    lcsIdle,
    STR_EMPTYSPACE
};
#endif

#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
bool setWifiUpdateModeFromCrsf()
{
  if (!WmAnalogWifi::canStart(millis()))
    return false;
  InBindingMode = false;
  setConnectionState(wifiUpdate);
  return true;
}

bool TXModuleEndpoint::rejectUntrustedWifiWrite(const CRSFConnector *connector, const crsf_header_t *message)
{
  if (message->type != CRSF_FRAMETYPE_PARAMETER_WRITE ||
      message->frame_size < CRSF_EXT_FRAME_SIZE(2))
    return false;
  const bool serial = CRSFHandset::isSerialConnector(connector);
#if defined(WMESPNOW)
  const bool wireless = WmTxEspNow::isWirelessConnector(connector);
#else
  const bool wireless = false;
#endif
  if (WmAnalogWifi::commandSourceAllowed(serial, wireless))
    return false;
  const auto *ext = reinterpret_cast<const crsf_ext_header_t *>(message);
  if ((ext->dest_addr != CRSF_ADDRESS_CRSF_TRANSMITTER && ext->dest_addr != CRSF_ADDRESS_BROADCAST) ||
      ext->payload[0] != luaWebUpdate.common.id)
    return false;
  sendCommandResponseTo(ext->orig_addr, &luaWebUpdate, lcsIdle, "Active CRSF input only");
  return true;
}
#endif

static void setBleJoystickMode()
{
  setConnectionState(bleJoystick);
}

void TXModuleEndpoint::handleWifiBle(propertiesCommon *item, uint8_t arg)
{
  commandParameter *cmd = (commandParameter *)item;
  void (*setTargetState)();
  connectionState_e targetState;
  const char *textConfirm;
  const char *textRunning;
  if ((void *)item == (void *)&luaWebUpdate)
  {
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
    const bool requireCrsfAuthorization = WmAnalogWifi::requiresCrsfAuthorization();
    if (requireCrsfAuthorization &&
        ((commandStep_e)arg == lcsClick || (commandStep_e)arg == lcsConfirmed) &&
        WmAnalogArming::activeArmed(millis()))
    {
      sendCommandResponse(cmd, lcsIdle, "Disarm active CRSF input");
      return;
    }
    if (requireCrsfAuthorization && (commandStep_e)arg == lcsClick)
    {
      sendCommandResponse(cmd, lcsAskConfirm, "Enter WiFi Update?");
      return;
    }
    if (requireCrsfAuthorization && (commandStep_e)arg == lcsConfirmed && cmd->step != lcsAskConfirm)
      return;
#endif
    setTargetState = &setWifiUpdateMode;
    textConfirm = "Enter WiFi Update?";
    textRunning = "WiFi Running...";
    targetState = wifiUpdate;
  }
  else
  {
    setTargetState = &setBleJoystickMode;
    textConfirm = "Start BLE Joystick?";
    textRunning = "Joystick Running...";
    targetState = bleJoystick;
  }

  switch ((commandStep_e)arg)
  {
    case lcsClick:
      if (connectionState == connected)
      {
        sendCommandResponse(cmd, lcsAskConfirm, textConfirm);
        return;
      }
      // fallthrough (clicking while not connected goes right to execute)

    case lcsConfirmed:
      sendCommandResponse(cmd, lcsExecuting, textRunning);
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
      if ((void *)item == (void *)&luaWebUpdate && WmAnalogWifi::requiresCrsfAuthorization())
      {
        if (!setWifiUpdateModeFromCrsf())
          sendCommandResponse(cmd, lcsIdle, "Disarm active CRSF input");
        return;
      }
#endif
      setTargetState();
      break;

    case lcsCancel:
      sendCommandResponse(cmd, lcsIdle, STR_EMPTYSPACE);
      if (connectionState == targetState)
      {
        scheduleRebootTime(400);
      }
      break;

    default:
      sendCommandResponse(cmd, cmd->step, cmd->info);
      break;
  }
}
