#pragma once

#include "common.h"
#include "WmPwmConfig.h"

struct folderParameter;

#ifdef HAS_WM_MULTISWITCH
#define WM_RX_PWM_MODE_SUFFIX ";;MultiSwitch;Switch Status"
#else
#define WM_RX_PWM_MODE_SUFFIX ""
#endif

#if defined(WMEXTENSION) && defined(WMESCAPE32)
#define WM_RX_SERIAL_PROTOCOL_SUFFIX ";ESCape32"
#else
#define WM_RX_SERIAL_PROTOCOL_SUFFIX ""
#endif

namespace WmRxParameters
{
#if defined(WMEXTENSION) && defined(WMCRSF_CHAN_EXT)
constexpr uint8_t InputChannels = CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS;
#else
constexpr uint8_t InputChannels = CRSF_NUM_CHANNELS;
#endif

#if defined(WMEXTENSION)
constexpr const char *DisabledOption = ";Disabled";
#else
constexpr const char *DisabledOption = ";";
#endif

#if defined(WMEXTENSION) && (defined(HAS_WM_MULTISWITCH) || defined(WMSUMDV3_SWITCH) || defined(WMRGBLED_SWITCH))
extern folderParameter multiswitch;
#endif

#ifdef HAS_WM_MULTISWITCH
void appendOutputModes(char *modes, uint8_t output);
#else
inline void appendOutputModes(char *, uint8_t) {}
#endif
}
