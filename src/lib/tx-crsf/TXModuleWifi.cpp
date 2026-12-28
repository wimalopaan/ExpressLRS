#include "TXModuleEndpoint.h"

#include "CRSFHandset.h"
#include "devWIFI.h"
#include "rxtx_intf.h"
#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include "WmAnalogWifi.h"
#endif

#if defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
extern commandParameter luaWebUpdate;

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
bool TXModuleEndpoint::handleWmWifiBle(commandParameter *cmd, uint8_t arg)
{
  if (!WmAnalogWifi::requiresCrsfAuthorization())
    return false;
  if (((commandStep_e)arg == lcsClick || (commandStep_e)arg == lcsConfirmed) &&
      WmAnalogArming::activeArmed(millis()))
  {
    sendCommandResponse(cmd, lcsIdle, "Disarm active CRSF input");
    return true;
  }
  if ((commandStep_e)arg == lcsClick)
  {
    sendCommandResponse(cmd, lcsAskConfirm, "Enter WiFi Update?");
    return true;
  }
  if ((commandStep_e)arg == lcsConfirmed)
  {
    if (cmd->step == lcsAskConfirm)
    {
      sendCommandResponse(cmd, lcsExecuting, "WiFi Running...");
      if (!setWifiUpdateModeFromCrsf())
        sendCommandResponse(cmd, lcsIdle, "Disarm active CRSF input");
    }
    return true;
  }
  return false;
}
#endif
