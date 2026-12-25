#if defined(TARGET_RX)

#include "WmServoOutputs.h"
#include "ServoOutputDrive.h"
#include "../../src/wm_rx_output.h"

#if defined(WMEXTENSION) && !defined(HAS_WM_MULTISWITCH)
#include "../../src/rx_wmextension.h"
#include "RXEndpoint.h"
extern RXEndpoint crsfReceiver;
#endif

#ifdef HAS_WM_MULTISWITCH
#include "logging.h"
#include "rxtx_intf.h"
#include "RxRadioMode.h"
#endif

namespace WmServoOutputs
{
void writeOnOff(uint8_t ch, int8_t pin, bool on)
{
#if defined(WMEXTENSION)
    digitalWrite(pin, on);
#else
    digitalWrite(pin, outputDrive(ch) == odInverted ? !on : on);
#endif
}

void writePulse(pwm_channel_t channel, uint16_t us, const rx_config_pwm_t &config)
{
#if defined(WMEXTENSION)
    PWM.setMicroseconds(channel, us / (config.val.narrow + 1));
#else
    PWM.setMicroseconds(channel, us);
#endif
}

#if defined(WMEXTENSION) && !defined(HAS_WM_MULTISWITCH)
static bool mswState[PWM_MAX_CHANNELS];
static bool servoWriteFailsafe;

void setFailsafe(bool active)
{
    servoWriteFailsafe = active;
}

bool writeLegacy(const Context &ctx, uint8_t ch, uint16_t us, const rx_config_pwm_t &config)
{
    const bool useMsw = !servoWriteFailsafe && crsfReceiver.multiSwitch().hasSwitchData();
    const bool pwmChanged = ctx.values[ch] != us;
    const bool mswChanged = useMsw && mswState[ch] != crsfReceiver.multiSwitch().state(ch);
    if (ctx.pins[ch] != UNDEF_PIN && (pwmChanged || mswChanged))
    {
        ctx.values[ch] = us;
        mswState[ch] = crsfReceiver.multiSwitch().state(ch);
        const auto mode = config.getMode();
        if (mode == somOnOff)
        {
            if (useMsw)
                digitalWrite(ctx.pins[ch], crsfReceiver.multiSwitch().state(ch));
            else
            {
                digitalWrite(ctx.pins[ch], us > 1500);
                if (servoWriteFailsafe)
                {
                    // Force the switch state to be written again after failsafe.
                    ctx.values[ch] = UINT16_MAX;
                }
            }
        }
        else if (mode == som10KHzDuty)
            PWM.setDuty(ctx.channels[ch], constrain(us, 1000, 2000) - 1000);
        else
            writePulse(ctx.channels[ch], us, config);
    }
    return true;
}
#endif

#ifdef HAS_WM_MULTISWITCH
namespace
{
uint8_t multiswitchPins;
uint8_t multiswitchPwmRequested;
int8_t multiswitchStatusPin = UNDEF_PIN;

bool availablePin(int8_t pin)
{
    return pin != UNDEF_PIN && !isPrimarySerialPin(pin);
}

void stopPin(unsigned ch, const Context &ctx)
{
    const auto pin = ctx.pins[ch];
    if (ctx.channels[ch] != -1)
    {
        PWM.setDuty(ctx.channels[ch], 0);
        PWM.release(ctx.channels[ch]);
        ctx.channels[ch] = -1;
    }
    if (pin != UNDEF_PIN)
        digitalWrite(pin, outputDrive(ch) == odInverted);
    multiswitchPwmRequested &= ~(1U << ch);
    ctx.values[ch] = UINT16_MAX;
}
}

bool ownsOutput(uint8_t ch)
{
    return ch < WmMultiSwitch::Outputs && (multiswitchPins & (1U << ch));
}

bool isSwitchMode(eServoOutputMode mode)
{
    return mode == somMultiSwitch || mode == somMultiStatus;
}

bool configurePin(uint8_t ch, int8_t &pin, eServoOutputMode mode)
{
    if (mode == somMultiSwitch)
    {
        if (availablePin(pin) && ch < WmMultiSwitch::Outputs &&
            (!isMultiswitchUartMode() || pin != GPIO_PIN_BUTTON))
            multiswitchPins |= 1U << ch;
        else
            pin = UNDEF_PIN;
    }
    else if (mode == somMultiStatus)
    {
        if (pin != UNDEF_PIN && pin != GPIO_PIN_BUTTON && !isPrimarySerialPin(pin) && multiswitchStatusPin == UNDEF_PIN)
        {
            multiswitchStatusPin = pin;
            pinMode(pin, INPUT_PULLUP);
        }
        pin = UNDEF_PIN;
    }
    else if (isMultiswitchUartMode())
        pin = UNDEF_PIN;
    else
        return false;
    return true;
}

void initializationComplete()
{
    if (multiswitchPins)
        WmMultiSwitch::enableCommands();
}

bool skipConnectedInitialization(uint8_t ch, eServoOutputMode mode, const Context &ctx)
{
    return mode == somMultiStatus || (ownsOutput(ch) && ctx.pins[ch] == UNDEF_PIN);
}

void idlePins(int selectionLed)
{
    for (unsigned ch = 0; ch < WmMultiSwitch::Outputs && ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
    {
        const auto pin = GPIO_PIN_PWM_OUTPUTS[ch];
        if (config.GetPwmChannel(ch)->getMode() == somMultiSwitch && availablePin(pin) &&
            pin != GPIO_PIN_BUTTON && pin != selectionLed)
        {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, outputDrive(ch) == odInverted);
        }
    }
}

void releaseChangedPins(const Context &ctx)
{
    for (unsigned ch = 0; ch < WmMultiSwitch::Outputs; ++ch)
    {
        if ((multiswitchPins & (1U << ch)) && ctx.pins[ch] != UNDEF_PIN &&
            config.GetPwmChannel(ch)->getMode() != somMultiSwitch)
        {
            if (ctx.initialized || ctx.pins[ch] != GPIO_PIN_BUTTON)
                stopPin(ch, ctx);
            ctx.pins[ch] = UNDEF_PIN;
        }
    }
}

void releaseWifiPin(uint8_t ch, const Context &ctx)
{
    if (ownsOutput(ch) && ctx.pins[ch] != UNDEF_PIN &&
        (ctx.initialized || ctx.pins[ch] != GPIO_PIN_BUTTON))
        stopPin(ch, ctx);
}

bool uartMode()
{
    return isMultiswitchUartMode();
}

void update(uint32_t now, const Context &ctx, uint32_t failsafeTimeoutMs)
{
    const bool wired = isMultiswitchUartMode();
    if ((!ctx.initialized && !wired) || (!multiswitchPins && multiswitchStatusPin == UNDEF_PIN)) return;
    releaseChangedPins(ctx);
    uint8_t enabled = 0;
    for (unsigned ch = 0; ch < WmMultiSwitch::Outputs; ++ch)
        if ((multiswitchPins & (1U << ch)) && ctx.pins[ch] != UNDEF_PIN)
            enabled |= 1U << ch;
    int8_t statusPin = multiswitchStatusPin;
    if (statusPin != UNDEF_PIN)
    {
        bool configured = false;
        for (unsigned ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ++ch)
            if (GPIO_PIN_PWM_OUTPUTS[ch] == statusPin && config.GetPwmChannel(ch)->getMode() == somMultiStatus)
                configured = true;
        if (!configured) statusPin = UNDEF_PIN;
    }
    const bool valid = wired ? connectionState < MODE_STATES && WmMultiSwitch::uartConnected(now) :
        WmRxOutput::connected() && WmRxOutput::modelMatched() && teamraceHasModelMatch &&
        WmRxOutput::linkQualityValid() && ctx.lastUpdate && now - ctx.lastUpdate <= failsafeTimeoutMs;
    static bool wiredStarted = false;
    if (wired && !wiredStarted)
    {
        if (!valid)
        {
            WmMultiSwitch::update(now, false, 0, -1);
            return;
        }
        wiredStarted = true;
    }
    WmMultiSwitch::update(now, valid, enabled, statusPin);
    const auto &duties = WmMultiSwitch::duties();
    for (unsigned ch = 0; ch < WmMultiSwitch::Outputs; ++ch)
    {
        const unsigned bit = 1U << ch;
        if (!(enabled & bit)) continue;
        const auto pin = ctx.pins[ch];
        const bool inverted = outputDrive(ch) == odInverted;
        if (WmMultiSwitch::usesPwm(ch))
        {
            if (!(multiswitchPwmRequested & bit))
            {
                if (!valid) continue;
                multiswitchPwmRequested |= bit;
                digitalWrite(pin, inverted);
                ctx.channels[ch] = PWM.allocateLedc(pin, 10000U, inverted ? PWM_POLARITY_INVERTED : PWM_POLARITY_NORMAL);
                if (ctx.channels[ch] == -1)
                    ERRLN("No PWM channel for multiswitch output %u", ch + 1);
                ctx.values[ch] = UINT16_MAX;
            }
            if (ctx.channels[ch] != -1 && ctx.values[ch] != duties[ch])
                PWM.setDuty(ctx.channels[ch], duties[ch] * 10U);
        }
        else
        {
            if (multiswitchPwmRequested & bit) stopPin(ch, ctx);
            if (ctx.values[ch] != duties[ch]) digitalWrite(pin, (duties[ch] != 0) != inverted);
        }
        ctx.values[ch] = duties[ch];
    }
}
#endif
}
#endif
