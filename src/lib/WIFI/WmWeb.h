#pragma once

#include "WmWebRx.h"
#include <ArduinoJson.h>

class AsyncWebServer;
class AsyncWebServerRequest;

namespace WmWeb
{
#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32) && defined(TARGET_RX)
void addSettings(JsonObject settings);
void registerRoutes(AsyncWebServer &server, void (*corsPreflight)(AsyncWebServerRequest *));
#else
inline void addSettings(JsonObject) {}
inline void registerRoutes(AsyncWebServer &, void (*)(AsyncWebServerRequest *)) {}
#endif
}
