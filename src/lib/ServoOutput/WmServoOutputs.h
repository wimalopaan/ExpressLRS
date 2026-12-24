#pragma once

#include "common.h"
#include "PWM.h"
#include "config.h"

#if defined(WMEXTENSION) && defined(WMMULTISWITCH)
#include "WmMultiSwitchDevice.h"
#endif

namespace WmServoOutputs
{
struct Context
{
    int8_t *pins;
    pwm_channel_t *channels;
    uint16_t *values;
    const bool &initialized;
    const uint32_t &lastUpdate;
};

void writeOnOff(uint8_t ch, int8_t pin, bool on);
void writePulse(pwm_channel_t channel, uint16_t us, const rx_config_pwm_t &config);

#if defined(WMEXTENSION) && !defined(HAS_WM_MULTISWITCH)
void setFailsafe(bool active);
bool writeLegacy(const Context &ctx, uint8_t ch, uint16_t us, const rx_config_pwm_t &config);
#else
static inline void setFailsafe(bool) {}
static inline bool writeLegacy(const Context &, uint8_t, uint16_t, const rx_config_pwm_t &) { return false; }
#endif

#ifdef HAS_WM_MULTISWITCH
bool ownsOutput(uint8_t ch);
bool isSwitchMode(eServoOutputMode mode);
bool configurePin(uint8_t ch, int8_t &pin, eServoOutputMode mode);
void initializationComplete();
bool skipConnectedInitialization(uint8_t ch, eServoOutputMode mode, const Context &ctx);
void idlePins(int selectionLed);
void releaseChangedPins(const Context &ctx);
void releaseWifiPin(uint8_t ch, const Context &ctx);
bool uartMode();
void update(uint32_t now, const Context &ctx, uint32_t failsafeTimeoutMs);
#else
static inline bool ownsOutput(uint8_t) { return false; }
static inline bool isSwitchMode(eServoOutputMode) { return false; }
static inline bool configurePin(uint8_t, int8_t &, eServoOutputMode) { return false; }
static inline void initializationComplete() {}
static inline bool skipConnectedInitialization(uint8_t, eServoOutputMode, const Context &) { return false; }
static inline void idlePins(int) {}
static inline void releaseChangedPins(const Context &) {}
static inline void releaseWifiPin(uint8_t, const Context &) {}
static inline bool uartMode() { return false; }
static inline void update(uint32_t, const Context &, uint32_t) {}
#endif
}
