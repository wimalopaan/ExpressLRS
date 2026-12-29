#define TARGET_TX 1
#define WMEXTENSION 1
#define WMRXTX_ANALOG 1

#include "unity.h"
#include "config.h"
#include "logging.h"
#include <cstring>

TxConfig::TxConfig() : m_config{}, m_modified(0), m_model(m_config.model_config), m_modelId(0)
{
    m_config.safety.setDefaults();
}
void TxConfig::SetUID(uint8_t *) {}
TxConfig config;

namespace
{
using Calibration = tx_config_t::analog_calibration_t;
Calibration stored;
WmTxSafetySettings storedSafety;
unsigned reads, writes;
bool readOk;
bool writeOk = true;
bool correctKey, correctSize;
}

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
static esp_err_t nvs_get_blob(int, const char *key, void *value, size_t *length)
{
    ++reads;
    const bool safety = strcmp("wm_tx_safety", key) == 0;
    correctKey = correctKey && (safety || strcmp("calibration", key) == 0);
    const size_t size = safety ? sizeof(storedSafety) : sizeof(stored);
    correctSize = correctSize && *length == size;
    if (!readOk) return 1;
    memcpy(value, safety ? static_cast<const void *>(&storedSafety) : static_cast<const void *>(&stored), *length);
    return ESP_OK;
}
static esp_err_t nvs_set_blob(int, const char *key, const void *value, size_t length)
{
    ++writes;
    const bool safety = strcmp("wm_tx_safety", key) == 0;
    correctKey = correctKey && (safety || strcmp("calibration", key) == 0);
    const size_t size = safety ? sizeof(storedSafety) : sizeof(stored);
    correctSize = correctSize && length == size;
    if (!writeOk) return 1;
    memcpy(safety ? static_cast<void *>(&storedSafety) : static_cast<void *>(&stored), value, length);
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
    void loadWmSafety();
    bool commitWmSafety();
};

#define PLATFORM_ESP32 1
#define TxConfig WmTxConfigFixture
#include "../../lib/CONFIG/WmTxConfig.cpp"
#undef TxConfig
#undef PLATFORM_ESP32

void wmTxSafetyDefaultsAndPersistence()
{
    TEST_ASSERT_FALSE(config.GetAutoArm());
    TEST_ASSERT_FALSE(config.IsModified());
    config.SetAutoArm(true);
    TEST_ASSERT_TRUE(config.GetAutoArm());
    TEST_ASSERT_TRUE(config.IsModified());
    config.SetRemoteLossFallback(0, CRSF_CHANNEL_VALUE_STD_MAX);
    config.SetRemoteLossFallback(1, CRSF_CHANNEL_VALUE_STD_MIN - 1);
    config.SetRemoteLossFallback(WM_TX_FALLBACK_CHANNELS, CRSF_CHANNEL_VALUE_STD_MIN);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MAX, config.GetRemoteLossFallback(0));
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_MID, config.GetRemoteLossFallback(1));
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_MID, config.GetRemoteLossFallback(WM_TX_FALLBACK_CHANNELS));
    config.SetAutoArm(false);
    config.SetRemoteLossFallback(0, CRSF_CHANNEL_VALUE_MID);
    WmTxConfigFixture fixture;
    auto &safety = fixture.m_config.safety;
    safety.setDefaults();
    TEST_ASSERT_TRUE(safety.valid());
    TEST_ASSERT_EQUAL_UINT8(0, safety.autoArm);
    for (unsigned i = 0; i < 32; ++i)
        TEST_ASSERT_EQUAL_UINT16(i == 2 || i == 4 ? CRSF_CHANNEL_VALUE_STD_MIN : CRSF_CHANNEL_VALUE_MID,
                                 safety.fallback[i]);
    reads = writes = 0;
    correctKey = correctSize = true;
    readOk = false;
    fixture.loadWmSafety();
    TEST_ASSERT_TRUE(safety.valid());
    safety.autoArm = 1;
    safety.fallback[0] = CRSF_CHANNEL_VALUE_STD_MAX;
    safety.fallback[31] = CRSF_CHANNEL_VALUE_STD_MIN;
    safety.seal();
    TEST_ASSERT_TRUE(fixture.commitWmSafety());
    TEST_ASSERT_EQUAL_UINT(0, writes);
    fixture.m_modified = EVENT_CONFIG_MAIN_CHANGED;
    writeOk = false;
    TEST_ASSERT_FALSE(fixture.commitWmSafety());
    writeOk = true;
    TEST_ASSERT_TRUE(fixture.commitWmSafety());
    TEST_ASSERT_EQUAL_UINT(2, writes);
    safety.setDefaults();
    readOk = true;
    fixture.loadWmSafety();
    TEST_ASSERT_EQUAL_UINT8(1, safety.autoArm);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MAX, safety.fallback[0]);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MIN, safety.fallback[31]);
    TEST_ASSERT_TRUE(correctKey);
    TEST_ASSERT_TRUE(correctSize);

    storedSafety.fallback[0]--;
    safety.setDefaults();
    fixture.loadWmSafety();
    TEST_ASSERT_EQUAL_UINT8(0, safety.autoArm);
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_MID, safety.fallback[0]);
    storedSafety.setDefaults();
    storedSafety.fallback[2] = 0;
    storedSafety.seal();
    fixture.loadWmSafety();
    TEST_ASSERT_EQUAL_UINT16(CRSF_CHANNEL_VALUE_STD_MIN, safety.fallback[2]);
}

void wmTxCalibrationKeepsBlobAndDirtyGating()
{
    wmTxSafetyDefaultsAndPersistence();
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
