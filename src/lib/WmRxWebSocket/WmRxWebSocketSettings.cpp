#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRX_WEBSOCKET) && \
    defined(TARGET_RX) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)

#include "WmRxWebSocketSettings.h"

#include <cstring>
#include <nvs.h>

namespace WmRxWebSocketSettings
{
bool setPassword(const char *password)
{
    if (!password)
        return false;
    const size_t length = strnlen(password, MaxPasswordLength + 1);
    if (length != 0 && (length < 12 || length > MaxPasswordLength))
        return false;
    for (size_t i = 0; i < length; ++i)
        if (password[i] < 0x20 || password[i] > 0x7e)
            return false;
    nvs_handle_t handle;
    bool ok = nvs_open("wmrxws", NVS_READWRITE, &handle) == ESP_OK;
    if (ok)
    {
        ok = nvs_set_str(handle, "password", password) == ESP_OK && nvs_commit(handle) == ESP_OK;
        nvs_close(handle);
    }
    return ok;
}

bool readPassword(char *password, size_t capacity)
{
    if (!password || capacity < MaxPasswordLength + 1)
        return false;
    nvs_handle_t handle;
    if (nvs_open("wmrxws", NVS_READONLY, &handle) != ESP_OK)
        return false;
    size_t size = capacity;
    const bool ok = nvs_get_str(handle, "password", password, &size) == ESP_OK && size >= 13;
    nvs_close(handle);
    if (!ok)
        password[0] = '\0';
    return ok;
}
}
#endif
