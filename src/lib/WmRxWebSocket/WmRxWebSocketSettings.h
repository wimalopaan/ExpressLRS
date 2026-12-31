#pragma once

#include <stddef.h>

namespace WmRxWebSocketSettings
{
constexpr size_t MaxPasswordLength = 32;
bool setPassword(const char *password);
bool readPassword(char *password, size_t capacity);
}
