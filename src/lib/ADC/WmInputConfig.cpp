#include "targets.h"

#if defined(TARGET_TX) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include <LittleFS.h>
#include "common.h"
#include "options.h"
#include "WmAnalogArming.h"
#include "WmInputConfigJson.h"
#include "WmInputConfigStorage.h"
#if defined(PLATFORM_ESP32)
#include <driver/gpio.h>
#endif

namespace WmInputConfig
{
static_assert(maxAnalogInputs == MAX_ADC_CHANNELS, "Input editor and ADC channel limits must agree");
namespace
{
Config config;
Config originalConfig;
String original;
bool loaded = false;
bool fileWasPresent = false;
uint8_t changed = 0;

bool readLayout(String &value, bool &hasFile)
{
    hasFile = LittleFS.exists("/hardware.json");
    if (!hasFile)
    {
        value = getHardware();
        return value.length() != 0;
    }
    File file = LittleFS.open("/hardware.json", "r");
    if (!file || file.isDirectory())
        return false;
    const size_t size = file.size();
    value = "";
    if (!size || !value.reserve(size))
    {
        file.close();
        return false;
    }
    char buffer[129];
    while (value.length() < size)
    {
        const size_t remaining = size - value.length();
        const size_t requested = remaining < sizeof(buffer) - 1 ? remaining : sizeof(buffer) - 1;
        const auto count = file.read((uint8_t *)buffer, requested);
        if (count <= 0 || size_t(count) > requested)
        {
            file.close();
            return false;
        }
        buffer[count] = '\0';
        if (!value.concat(buffer, count))
        {
            file.close();
            return false;
        }
    }
    file.close();
    return value.length() == size;
}

bool validPin(int pin, bool output)
{
#if defined(PLATFORM_ESP32)
#if defined(CONFIG_IDF_TARGET_ESP32)
    if (pin >= 6 && pin <= 11)
        return false;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
    if (pin >= 12 && pin <= 17)
        return false;
#elif defined(CONFIG_IDF_TARGET_ESP32S3)
    if (pin >= 26 && pin <= 37)
        return false;
#endif
    return output ? GPIO_IS_VALID_OUTPUT_GPIO(pin) : GPIO_IS_VALID_GPIO(pin);
#elif defined(PLATFORM_ESP8266)
    return pin >= 0 && pin <= 16 && !(pin >= 6 && pin <= 11) &&
           (!output || (pin != 1 && pin != 3));
#else
    return false;
#endif
}

bool reservedPin(int pin, bool bus)
{
    const nameType reserved[] = {
        HARDWARE_serial_rx, HARDWARE_serial_tx, HARDWARE_serial1_rx, HARDWARE_serial1_tx,
        HARDWARE_serial2_rx, HARDWARE_serial2_tx, HARDWARE_radio_busy, HARDWARE_radio_busy_2,
        HARDWARE_radio_dio0, HARDWARE_radio_dio0_2, HARDWARE_radio_dio1, HARDWARE_radio_dio1_2,
        HARDWARE_radio_miso, HARDWARE_radio_mosi, HARDWARE_radio_nss, HARDWARE_radio_nss_2,
        HARDWARE_radio_rst, HARDWARE_radio_rst_2, HARDWARE_radio_sck, HARDWARE_ant_ctrl,
        HARDWARE_power_enable, HARDWARE_power_apc2, HARDWARE_power_rxen, HARDWARE_power_txen,
        HARDWARE_power_rxen_2, HARDWARE_power_txen_2, HARDWARE_power_pdet,
        HARDWARE_joystick, HARDWARE_five_way1, HARDWARE_five_way2, HARDWARE_five_way3,
        HARDWARE_button, HARDWARE_button2, HARDWARE_led, HARDWARE_led_blue, HARDWARE_led_green,
        HARDWARE_led_green_red, HARDWARE_led_red, HARDWARE_led_red_green, HARDWARE_led_rgb,
        HARDWARE_screen_cs, HARDWARE_screen_dc, HARDWARE_screen_mosi, HARDWARE_screen_rst,
        HARDWARE_screen_bl, HARDWARE_backpack_boot, HARDWARE_backpack_en,
        HARDWARE_debug_backpack_rx, HARDWARE_debug_backpack_tx, HARDWARE_misc_gsensor_int,
        HARDWARE_misc_buzzer, HARDWARE_misc_fan_en, HARDWARE_misc_fan_pwm, HARDWARE_misc_fan_tacho,
        HARDWARE_vbat, HARDWARE_vsrc1, HARDWARE_vsrc2, HARDWARE_vsrc3, HARDWARE_gauge_pwm
    };
    for (const auto field : reserved)
        if (hardware_pin(field) == pin)
            return true;
    const bool sharedScreenBus = bus && hardware_pin(HARDWARE_screen_cs) < 0 &&
        config.sda == hardware_pin(HARDWARE_screen_sda) && config.scl == hardware_pin(HARDWARE_screen_sck);
    return !sharedScreenBus &&
        (hardware_pin(HARDWARE_screen_sda) == pin || hardware_pin(HARDWARE_screen_sck) == pin);
}
}

bool begin()
{
    const bool previouslyLoadedFile = loaded && fileWasPresent;
    loaded = false;
    changed = 0;
    bool hasFile;
    if (!readLayout(original, hasFile) || (previouslyLoadedFile && !hasFile))
        return false;
    JsonDocument doc;
    if (deserializeJson(doc, original) || !load(doc, config))
        return false;
    originalConfig = config;
    fileWasPresent = hasFile;
    loaded = true;
    return true;
}

bool ready() { return loaded; }
Config &staged() { return config; }
void markDirty(uint8_t fields) { changed |= fields; }
uint8_t dirty() { return changed; }

const char *save()
{
    if (!loaded)
        return "Invalid hardware layout";
    if (!changed)
        return "No changes";
    if (WmAnalogArming::activeArmed(millis()))
        return "Disarm active CRSF input";
    if (const char *error = validate(config, validPin, reservedPin, &originalConfig))
        return error;
#if defined(PLATFORM_ESP32) && defined(WMESPNOW)
    if (!firmwareOptions.is_airport)
        if (const char *error = validateWifiPins(config, SOC_ADC_MAX_CHANNEL_NUM,
                                                 [](int pin) { return digitalPinToAnalogChannel(pin); }))
            return error;
#endif
    {
        String current;
        bool hasFile;
        if (!readLayout(current, hasFile) || hasFile != fileWasPresent || current != original)
            return "Layout changed; restart";
    }

    JsonDocument doc;
    if (deserializeJson(doc, original) || !merge(doc, config, changed))
        return "Cannot update layout";
    String output;
    const size_t size = measureJson(doc);
    if (!output.reserve(size) || serializeJson(doc, output) != size)
        return "Out of memory";
    if (WmAnalogArming::activeArmed(millis()))
        return "Disarm active CRSF input";

    if (const char *error = writeLayoutAtomically(LittleFS, output))
        return error;
    original = output;
    originalConfig = config;
    fileWasPresent = true;
    changed = 0;
    return nullptr;
}
}
#endif
