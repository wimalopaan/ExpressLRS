#if defined(TARGET_RX)

#include "WmSerial.h"
#if defined(WMEXTENSION)
#include "SerialSUMD3.h"
#include "RXEndpoint.h"

extern RXEndpoint crsfReceiver;
#else
#include "SerialSUMD.h"
#endif

namespace WmSerial
{
SerialIO *createSumd(Stream &output, Stream &input)
{
#if defined(WMEXTENSION)
    return new SerialSUMD3(output, input, crsfReceiver.multiSwitch());
#else
    return new SerialSUMD(output, input);
#endif
}
}

#if defined(TARGET_RX) && defined(WMEXTENSION) && defined(WMMULTISWITCH) && defined(PLATFORM_ESP32)
#include "SerialCRSF.h"
#include "RxRadioMode.h"
#include "options.h"
#include <driver/uart.h>

namespace WmSerial
{
bool setupMultiswitch(SerialIO *&serial, uint32_t &baud, bool invertFix)
{
    if (!isMultiswitchUartMode())
        return false;
    baud = firmwareOptions.uart_baud;
    if (invertFix)
        uart_set_line_inverse(0, UART_SIGNAL_INV_DISABLE);
    Serial.begin(baud, SERIAL_8N1, GPIO_PIN_RCSIGNAL_RX, GPIO_PIN_RCSIGNAL_TX, false);
    serial = new SerialCRSF(Serial, Serial, true);
    return true;
}
}
#endif

#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32)
#include "SerialESCape32.h"
#include "logging.h"
#include <hal/gpio_hal.h>

std::array<ESCape32Status, 2> escape32_status{};
std::array<SerialEventFlags, 2> serial_events{};

namespace WmSerial
{
SerialIO *startSecondary(eSerial1Protocol protocol, HardwareSerial &uart, int8_t txPin,
                         uint8_t uartNum, const char *name)
{
    if (protocol != PROTOCOL_SERIAL1_ESCAPE32) return nullptr;
#if !defined(WMESCAPE32_USE_SIMULTANEOUSLY)
    if (escape32_status[0].attached || escape32_status[1].attached)
    {
        DBGLN("%s: ESCape32 is already active on another UART", name);
        return nullptr;
    }
#endif
    uart.begin(38400, SERIAL_8N1, txPin, txPin, false);
    uart.setMode(UART_MODE_RS485_HALF_DUPLEX);
    static constexpr gpio_hal_context_t gpio = {GPIO_HAL_GET_HW(GPIO_PORT_0)};
    gpio_hal_od_enable(&gpio, (gpio_num_t)txPin);
    gpio_pullup_en((gpio_num_t)txPin);
    return new SerialESCape32(uart, uart, escape32_status[uartNum - 1], serial_events[uartNum - 1], uartNum);
}
}
#endif
#endif
