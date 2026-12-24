#pragma once

#include "targets.h"
#include <cstdint>

class SerialIO;
#if defined(PLATFORM_ESP32)
enum eSerial1Protocol : uint8_t;
class HardwareSerial;
#endif

namespace WmSerial
{
SerialIO *createSumd(Stream &output, Stream &input);

#if defined(PLATFORM_ESP32)
#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(TARGET_RX)
SerialIO *startSecondary(eSerial1Protocol protocol, HardwareSerial &uart, int8_t txPin,
                         uint8_t uartNum, const char *name);
#else
inline SerialIO *startSecondary(eSerial1Protocol, HardwareSerial &, int8_t, uint8_t, const char *) { return nullptr; }
#endif
#endif
}
