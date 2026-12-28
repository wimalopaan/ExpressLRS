#include "WmWeb.h"

#if defined(WMEXTENSION) && defined(WMESCAPE32) && defined(PLATFORM_ESP32) && defined(TARGET_RX)
#include <ESPAsyncWebServer.h>
#include "common.h"
#include "logging.h"
#include "../../src/rx-serial/Escape32FirmwareBuffer.h"
#include "../../src/rx-serial/SerialESCape32.h"

FirmwareBuffer *firmwareBuffer = nullptr;
extern std::array<ESCape32Status, 2> escape32_status;

namespace WmWeb
{
void addSettings(JsonObject settings)
{
    {
        const auto escape32Field = [](String ESCape32Status::*field) {
            String s;
            for (size_t i = 0; i < (SOC_UART_NUM > 2 ? 2U : 1U); ++i) {
                std::lock_guard<std::mutex> lock{escape32_status[i].mutex};
                s += String{i ? "; [Serial" : "[Serial"} + String(i + 2) + String{"]: "} + escape32_status[i].*field;
            }
            return s;
        };
        settings["escape32_fw"] = escape32Field(&ESCape32Status::firmware);
        settings["escape32_bl"] = escape32Field(&ESCape32Status::bootloader);
        settings["escape32_target"] = escape32Field(&ESCape32Status::target);
        settings["escape32_status"] = escape32Field(&ESCape32Status::actual);
        settings["escape32_update"] = escape32Field(&ESCape32Status::update);
        settings["escape32_input"] = escape32Field(&ESCape32Status::input);
        settings["escape32_telem"] = escape32Field(&ESCape32Status::telem);
        settings["escape32_id"] = escape32Field(&ESCape32Status::id);
    }
}

static bool escape32UploadAccepted = false;
static bool escape32UploadOverflow = false;

static void ESCape32UploadResponseHandler(AsyncWebServerRequest *request) {
    if (connectionState != wifiUpdate) {
        request->send(409, "application/json", "{\"status\": \"error\", \"msg\": \"Enter WiFi update mode with the radio link stopped before updating ESCape32.\"}");
        return;
    }
    DBGLN("ESCape32 update complete");
    if (!escape32UploadAccepted) {
        request->send(409, "application/json", "{\"status\": \"error\", \"msg\": \"ESCape32 update in progress or file too large.\"}");
        return;
    }
    String msg;
    if (firmwareBuffer && (firmwareBuffer->length > 0)) {
        if (firmwareBuffer->isBootloader) {
            msg = String("{\"status\": \"ok_boot\", \"msg\": \"Update complete.\"}");
        }
        else {
            msg = String("{\"status\": \"ok\", \"msg\": \"Update complete.\"}");
        }
    }
    else {
        msg = String("{\"status\": \"error\", \"msg\": \"Update Failed.\"}");
    }
    AsyncWebServerResponse *response = request->beginResponse(200, "application/json", msg);
    response->addHeader("Connection", "close");
    request->send(response);
}
static void ESCape32UploadDataHandler(AsyncWebServerRequest *request, const String& filename,
                                 size_t index, uint8_t *data, size_t len, bool final) {
    if (connectionState != wifiUpdate) {
        return;
    }
    DBGLN("ESCape32 data handler: n: %s i: %u, l: %u, f: %d", filename.c_str(), index, len, (int)final);
    if (index == 0) {
        // The serial device (core 1) reads firmwareBuffer only while a write is pending or running.
        const long header = request->header("X-FileSize").toInt();
        const size_t filesize = header > 0 ? size_t(header) : 0;
        escape32UploadOverflow = false;
        escape32UploadAccepted = !escape32Busy() && filesize <= FirmwareBuffer::MaxSize;
        if (!escape32UploadAccepted) {
            DBGLN("ESCape32 data handler: rejected (busy or too large: %u)", filesize);
            return;
        }
        const size_t required = std::max(size_t{4096}, filesize);
        if (firmwareBuffer && firmwareBuffer->size < required) {
            DBGLN("ESCape32 data handler: delete buffer");
            delete firmwareBuffer;
            firmwareBuffer = nullptr;
        }
        if (!firmwareBuffer) {
            DBGLN("ESCape32 data handler: alloc buffer: %u", required);
            firmwareBuffer = new FirmwareBuffer(required); // remains allocated until reboot
        }
        firmwareBuffer->length = 0;
    }
    if (!escape32UploadAccepted || !firmwareBuffer) {
        return;
    }
    if (index + len > firmwareBuffer->size) {
        escape32UploadOverflow = true;
    }
    else {
        memcpy(&firmwareBuffer->data[index], data, len);
    }
    if (!final) {
        return;
    }
    if (escape32UploadOverflow) {
        DBGLN("ESCape32 data handler: upload larger than buffer");
        firmwareBuffer->length = 0;
        return;
    }
    firmwareBuffer->length = (index + len);
    strlcpy(firmwareBuffer->name.data(), filename.c_str(), firmwareBuffer->name.size());
    DBGLN("ESCape32 data handler: final: l: %u: a: %x, b:%x", firmwareBuffer->length, firmwareBuffer->data[0], firmwareBuffer->data[1]);
    if ((firmwareBuffer->data[1] == 0x32) && (firmwareBuffer->data[0] == 0xea) && (firmwareBuffer->length > 4096)) {
        DBGLN("ESCape32 data handler: isFirmware");
        firmwareBuffer->isBootloader = false;
        serialEvent(SerialEvent::WriteFirmware);
    }
    else if (firmwareBuffer->length <= 4096) {
        DBGLN("ESCape32 data handler: isBootloader");
        if (!(firmwareBuffer->length & 1023) && firmwareBuffer->length != 4096) {
            DBGLN("ESCape32 data handler: augment");
            for(uint8_t i = 0; i < 4; ++i) {
                const uint16_t index = firmwareBuffer->length + i;
                if (index < firmwareBuffer->size) {
                    firmwareBuffer->data[index] = 0xff;
                }
            }
            firmwareBuffer->length += 4; // Ensure last block marker
        }
        firmwareBuffer->isBootloader = true;
        serialEvent(SerialEvent::WriteBootloader);
    }
    else {
        firmwareBuffer->length = 0;
        DBGLN("ESCape32 data handler: unrecognized");
    }
}

void registerRoutes(AsyncWebServer &server, void (*corsPreflight)(AsyncWebServerRequest *))
{
    server.on("/ESCape32Upload", HTTP_POST, ESCape32UploadResponseHandler, ESCape32UploadDataHandler);
    server.on("/ESCape32Upload", HTTP_OPTIONS, corsPreflight);
}
}
#endif
