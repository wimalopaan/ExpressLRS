#pragma once

#include <stdint.h>

namespace WmFeatures
{
// The version identifies the WM compatibility baseline, not the upstream OTA version.
constexpr uint32_t Version = 3;

// These bit assignments are a public diagnostic format. Never renumber or reuse a bit.
enum class Feature : uint32_t
{
    Extension             = 1u << 0,  // WMEXTENSION
    CrsfChannels32        = 1u << 1,  // WMCRSF_CHAN_EXT
    CrsfOutputConcat      = 1u << 2,  // WMCRSF_CH_OUT_CONCAT
    CrsfNoHighChannels    = 1u << 3,  // WMCRSF_NO_HIGH_CHANNELS
    SumdSwap              = 1u << 4,  // WMSUMDV3_SWAP
    SumdSwitch            = 1u << 5,  // WMSUMDV3_SWITCH
    RgbLedSwitch          = 1u << 6,  // WMRGBLED_SWITCH
    Filter32              = 1u << 7,  // WMFILTER32
    Escape32              = 1u << 8,  // WMESCAPE32
    Escape32Simultaneous  = 1u << 9,  // WMESCAPE32_USE_SIMULTANEOUSLY
    Multiswitch           = 1u << 10, // WMMULTISWITCH
    EspNow                = 1u << 11, // WMESPNOW
    EspNowSlave           = 1u << 12, // WMESPNOW_SLAVE
    EspNowBridge          = 1u << 13, // WMESPNOW_BRIDGE
    EspNowTelemetry       = 1u << 14, // WMESPNOW_TELEMETRY_BROADCAST
    Relay                 = 1u << 15, // WMRELAY
    Analog                = 1u << 16, // WMRXTX_ANALOG
    I2cAds1015            = 1u << 17, // WMI2C_ADS1015
    I2cPcal8              = 1u << 18, // WMI2C_PCAL8
};

// Build capabilities, not runtime mode, device configuration or hardware detection.
constexpr uint32_t Mask = 0u
#if defined(WMEXTENSION)
    | static_cast<uint32_t>(Feature::Extension)
#if defined(WMCRSF_CHAN_EXT) && (defined(TARGET_TX) || defined(TARGET_RX))
    | static_cast<uint32_t>(Feature::CrsfChannels32)
#endif
#if defined(TARGET_RX)
#if defined(WMCRSF_CHAN_EXT) && !defined(WMCRSF_NO_HIGH_CHANNELS) && defined(WMCRSF_CH_OUT_CONCAT)
    | static_cast<uint32_t>(Feature::CrsfOutputConcat)
#endif
#if defined(WMCRSF_CHAN_EXT) && defined(WMCRSF_NO_HIGH_CHANNELS)
    | static_cast<uint32_t>(Feature::CrsfNoHighChannels)
#endif
#if defined(WMSUMDV3_SWAP)
    | static_cast<uint32_t>(Feature::SumdSwap)
#endif
#if defined(WMSUMDV3_SWITCH)
    | static_cast<uint32_t>(Feature::SumdSwitch)
#endif
#if defined(WMRGBLED_SWITCH)
    | static_cast<uint32_t>(Feature::RgbLedSwitch)
#endif
#if defined(WMCRSF_CHAN_EXT) && defined(WMFILTER32)
    | static_cast<uint32_t>(Feature::Filter32)
#endif
#if defined(PLATFORM_ESP32) && defined(WMESCAPE32)
    | static_cast<uint32_t>(Feature::Escape32)
#if defined(WMESCAPE32_USE_SIMULTANEOUSLY)
    | static_cast<uint32_t>(Feature::Escape32Simultaneous)
#endif
#endif
#if defined(PLATFORM_ESP32) && defined(WMMULTISWITCH)
    | static_cast<uint32_t>(Feature::Multiswitch)
#endif
#endif
#if defined(WMESPNOW) && (defined(TARGET_TX) || defined(TARGET_RX))
    | static_cast<uint32_t>(Feature::EspNow)
#if defined(TARGET_RX) && defined(WMESPNOW_SLAVE)
    | static_cast<uint32_t>(Feature::EspNowSlave)
#endif
#if defined(TARGET_TX) && defined(WMESPNOW_BRIDGE)
    | static_cast<uint32_t>(Feature::EspNowBridge)
#endif
#if defined(WMESPNOW_TELEMETRY_BROADCAST) && (defined(TARGET_TX) || (defined(TARGET_RX) && !defined(WMESPNOW_SLAVE)))
    | static_cast<uint32_t>(Feature::EspNowTelemetry)
#endif
#endif
#if defined(TARGET_TX) && defined(WMRELAY)
    | static_cast<uint32_t>(Feature::Relay)
#endif
#if defined(TARGET_TX) && defined(WMRXTX_ANALOG)
    | static_cast<uint32_t>(Feature::Analog)
#if defined(WMI2C_ADS1015)
    | static_cast<uint32_t>(Feature::I2cAds1015)
#endif
#if defined(WMI2C_PCAL8)
    | static_cast<uint32_t>(Feature::I2cPcal8)
#endif
#endif
#endif
    ;
}
