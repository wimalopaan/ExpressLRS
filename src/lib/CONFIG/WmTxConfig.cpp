#include "config.h"

#if defined(TARGET_TX) && defined(PLATFORM_ESP32) && defined(WMEXTENSION) && defined(WMRXTX_ANALOG)
#include "logging.h"

void TxConfig::loadWmCalibration()
{
    tx_config_t::analog_calibration_t values;
    size_t l = sizeof(m_config.calibration);
    if (nvs_get_blob(handle, "calibration", &values, &l) == ESP_OK) {
        DBGLN("calib ok %u", l);
        for (uint8_t i = 0; i < MAX_ADC_CHANNELS; ++i) {
            m_config.calibration.channels[i] = values.channels[i];
        }
        m_config.calibration.vbat = values.vbat;
    }
    else {
        DBGLN("calib NOK");
    }
}

void TxConfig::commitWmCalibration()
{
    if (m_modified & EVENT_CONFIG_CALIBRATION_CHANGED) {
        const size_t l = sizeof(m_config.calibration);
        esp_err_t r = nvs_set_blob(handle, "calibration", &m_config.calibration, l);
        if (r != ESP_OK) {
            DBGLN("set blob FAILED");
        }
        else {
            DBGLN("set blob OK: %u", l);
        }
    }
}

void TxConfig::loadWmSafety()
{
    WmTxSafetySettings values;
    size_t length = sizeof(values);
    if (nvs_get_blob(handle, "wm_tx_safety", &values, &length) == ESP_OK &&
        length == sizeof(values) && values.valid())
        m_config.safety = values;
}

bool TxConfig::commitWmSafety()
{
    if (m_modified & EVENT_CONFIG_MAIN_CHANGED)
    {
        const esp_err_t result = nvs_set_blob(handle, "wm_tx_safety", &m_config.safety, sizeof(m_config.safety));
        if (result != ESP_OK)
        {
            DBGLN("safety settings write failed: %d", result);
            return false;
        }
    }
    return true;
}
#endif
