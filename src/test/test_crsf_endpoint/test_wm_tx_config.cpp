#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1

#include "unity.h"
#include "config.h"
#include "logging.h"
#include <cstring>

namespace
{
using Calibration = tx_config_t::analog_calibration_t;
Calibration stored;
unsigned reads, writes;
bool readOk;
bool correctKey, correctSize;
}

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
static esp_err_t nvs_get_blob(int, const char *key, void *value, size_t *length)
{
    ++reads;
    correctKey = correctKey && strcmp("calibration", key) == 0;
    correctSize = correctSize && *length == sizeof(stored);
    if (!readOk) return 1;
    memcpy(value, &stored, *length);
    return ESP_OK;
}
static esp_err_t nvs_set_blob(int, const char *key, const void *value, size_t length)
{
    ++writes;
    correctKey = correctKey && strcmp("calibration", key) == 0;
    correctSize = correctSize && length == sizeof(stored);
    memcpy(&stored, value, length);
    return ESP_OK;
}

class WmTxConfigFixture
{
public:
    tx_config_t m_config{};
    uint32_t m_modified = 0;
    int handle = 0;
    void loadWmCalibration();
    void commitWmCalibration();
};

#define PLATFORM_ESP32 1
#define TxConfig WmTxConfigFixture
#include "../../lib/CONFIG/WmTxConfig.cpp"
#undef TxConfig
#undef PLATFORM_ESP32

void wmTxCalibrationKeepsBlobAndDirtyGating()
{
    WmTxConfigFixture fixture;
    stored = {};
    stored.vbat = 7123;
    for (unsigned i = 0; i < MAX_ADC_CHANNELS; ++i) {
        stored.channels[i].min = i;
        stored.channels[i].mid = i + 100;
        stored.channels[i].max = i + 200;
    }
    reads = writes = 0;
    correctKey = correctSize = true;
    readOk = true;
    fixture.loadWmCalibration();
    TEST_ASSERT_EQUAL_UINT(1, reads);
    TEST_ASSERT_EQUAL_MEMORY(&stored, &fixture.m_config.calibration, sizeof(stored));

    fixture.m_config.calibration.vbat = 7654;
    readOk = false;
    fixture.loadWmCalibration();
    TEST_ASSERT_EQUAL_UINT16(7654, fixture.m_config.calibration.vbat);
    fixture.commitWmCalibration();
    TEST_ASSERT_EQUAL_UINT(0, writes);

    fixture.m_modified = EVENT_CONFIG_CALIBRATION_CHANGED;
    fixture.commitWmCalibration();
    TEST_ASSERT_EQUAL_UINT(1, writes);
    TEST_ASSERT_TRUE(correctKey);
    TEST_ASSERT_TRUE(correctSize);
    TEST_ASSERT_EQUAL_MEMORY(&fixture.m_config.calibration, &stored, sizeof(stored));
}
