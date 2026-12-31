#pragma once

#include <stddef.h>

namespace WmRxCertificate
{
bool load();
bool generate();
const char *authority();
const char *certificate();
const char *privateKey();
}
