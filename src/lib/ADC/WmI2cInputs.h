#pragma once

#include "targets.h"

#ifdef HAS_WM_I2C_INPUTS
#include "device.h"
#include "WmI2cScan.h"
#ifdef WMI2C_PCAL8
#include "WmMultiSwitchMerge.h"
#endif

extern device_t WmI2cInputs_device;

namespace WmI2cInputs
{
constexpr uint8_t maxReportedDevices = 8;
enum class DeviceType : uint8_t { Ads1015, Pcal8 };
enum class DeviceState : uint8_t { Checking, Online, NoResponse, Lost, Inactive, NoBus };

struct DeviceStatus
{
    DeviceType type;
    uint8_t address;
    DeviceState state;
    uint8_t switchMask;
    uint8_t fallbackMask;
    uint8_t fallbackConflictMask;
    uint8_t switchValues[8];
};

bool deviceStatus(uint8_t index, DeviceStatus &status);
void startScan();
void cancelScan();
ScanStatus scanStatus();

#ifdef WMI2C_PCAL8
WmMultiSwitchMerge::Result mergeRemoteSwitchFrame(const uint8_t *input, size_t inputLength,
                                                   uint8_t *output, size_t capacity,
                                                   size_t &outputLength, bool remoteValid);
#endif

#ifdef WMI2C_ADS1015
uint8_t analogCount();
bool readAnalog(uint8_t index, uint16_t &value);
uint16_t analogFallback(uint8_t index);
#endif
}
#endif
