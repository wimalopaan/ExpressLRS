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
    if (length != 0 && (length < MinPasswordLength || length > MaxPasswordLength))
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
    size_t size = capacity;
    nvs_handle_t handle;
    esp_err_t result = nvs_open("wmrxws", NVS_READONLY, &handle);
    if (result == ESP_OK)
    {
        result = nvs_get_str(handle, "password", password, &size);
        nvs_close(handle);
    }
#if defined(WMRX_WSS_DEFAULT_PASSWORD)
    // Nothing or an empty password saved: use the binding phrase of the build.
    if (result == ESP_ERR_NVS_NOT_FOUND || (result == ESP_OK && size == 1))
    {
        static const char defaultPassword[] = {WMRX_WSS_DEFAULT_PASSWORD, 0};
        static_assert(sizeof(defaultPassword) <= MaxPasswordLength + 1, "WSS password too long");
        std::memcpy(password, defaultPassword, sizeof(defaultPassword));
        size = sizeof(defaultPassword);
        result = ESP_OK;
    }
#endif
    const bool ok = result == ESP_OK && size > MinPasswordLength; // size includes the NUL
    if (!ok)
        password[0] = '\0';
    return ok;
}
}
#endif
