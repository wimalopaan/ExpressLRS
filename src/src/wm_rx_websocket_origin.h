#pragma once

#include <cstring>

inline bool wmRxWebSocketOriginAllowed(const char *origin, const char *remoteOrigin)
{
    return origin && remoteOrigin &&
           (std::strcmp(origin, remoteOrigin) == 0 || std::strcmp(origin, "http://localhost:8080") == 0);
}
