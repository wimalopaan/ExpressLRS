#pragma once

#include <ArduinoJson.h>
#include "WmInputConfig.h"

namespace WmInputConfig
{
inline bool integerField(JsonVariantConst value, int16_t &out, int16_t defaultValue)
{
    if (value.isNull())
    {
        out = defaultValue;
        return true;
    }
    if (!value.is<int16_t>())
        return false;
    out = value.as<int16_t>();
    return true;
}

inline bool loadArray(JsonVariantConst value, int16_t *out, uint8_t width, uint8_t capacity, uint8_t &count)
{
    count = 0;
    if (value.isNull())
        return true;
    if (!value.is<JsonArrayConst>())
        return false;
    const JsonArrayConst array = value.as<JsonArrayConst>();
    if (array.size() % width || array.size() / width > capacity)
        return false;
    for (JsonVariantConst item : array)
    {
        if (!item.is<int16_t>())
            return false;
        *out++ = item.as<int16_t>();
    }
    count = array.size() / width;
    return true;
}

inline bool load(JsonDocument &doc, Config &config)
{
    if (!doc.is<JsonObject>())
        return false;
    Config result{};
    if (!integerField(doc["i2c_sda"], result.sda, -1) ||
        !integerField(doc["i2c_scl"], result.scl, -1) ||
        !loadArray(doc["adc_inputs"], result.gpio, 1, maxAnalogInputs, result.gpioCount))
        return false;
    int16_t ads[maxAnalogInputs * 3];
    int16_t switches[maxSwitchInputs * 5];
    if (!loadArray(doc["i2c_analog"], ads, 3, maxAnalogInputs, result.adsCount) ||
        !loadArray(doc["i2c_switch"], switches, 5, maxSwitchInputs, result.switchCount))
        return false;
    for (uint8_t i = 0; i < result.adsCount; ++i)
        result.ads[i] = {ads[i * 3], ads[i * 3 + 1], ads[i * 3 + 2]};
    for (uint8_t i = 0; i < result.switchCount; ++i)
    {
        int16_t fallback, mode;
        if (!decodeSwitchFallback(switches[i * 5 + 4], fallback, mode))
            return false;
        result.switches[i] = {switches[i * 5], switches[i * 5 + 1], switches[i * 5 + 2],
                              switches[i * 5 + 3], fallback, mode};
    }
    config = result;
    return true;
}

inline bool merge(JsonDocument &doc, const Config &config, uint8_t dirty)
{
    if (!doc.is<JsonObject>())
        return false;
    if (dirty & Bus)
    {
        doc["i2c_sda"] = config.sda;
        doc["i2c_scl"] = config.scl;
    }
    if (dirty & Gpio)
    {
        doc.remove("adc_inputs");
        JsonArray array = doc["adc_inputs"].to<JsonArray>();
        for (uint8_t i = 0; i < config.gpioCount; ++i)
            array.add(config.gpio[i]);
    }
    if (dirty & Ads)
    {
        doc.remove("i2c_analog");
        JsonArray array = doc["i2c_analog"].to<JsonArray>();
        for (uint8_t i = 0; i < config.adsCount; ++i)
        {
            array.add(config.ads[i].address);
            array.add(config.ads[i].input);
            array.add(config.ads[i].fallback);
        }
    }
    if (dirty & Switch)
    {
        doc.remove("i2c_switch");
        JsonArray array = doc["i2c_switch"].to<JsonArray>();
        for (uint8_t i = 0; i < config.switchCount; ++i)
        {
            const auto &entry = config.switches[i];
            array.add(entry.address);
            array.add(entry.input);
            array.add(entry.group);
            array.add(entry.slot);
            array.add(encodeSwitchFallback(entry.fallback, entry.mode));
        }
    }
    return !doc.overflowed();
}
}
