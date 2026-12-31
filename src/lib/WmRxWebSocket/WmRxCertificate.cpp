#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRX_WEBSOCKET) && \
    defined(TARGET_RX) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)

#include "WmRxCertificate.h"

#include <cstring>
#include <esp_system.h>
#include <nvs.h>
#include <mbedtls/ecp.h>
#include <mbedtls/oid.h>
#include <mbedtls/pk.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/x509_crt.h>

namespace
{
struct Credentials
{
    uint32_t version;
    char authority[1024];
    char certificate[1024];
    char privateKey[512];
};

Credentials credentials{};
constexpr uint32_t Version = 1;

int randomBytes(void *, unsigned char *output, size_t length)
{
    esp_fill_random(output, length);
    return 0;
}

bool valid(const Credentials &value)
{
    return value.version == Version &&
           std::memchr(value.authority, '\0', sizeof(value.authority)) &&
           std::memchr(value.certificate, '\0', sizeof(value.certificate)) &&
           std::memchr(value.privateKey, '\0', sizeof(value.privateKey)) &&
           value.authority[0] && value.certificate[0] && value.privateKey[0];
}

bool generateKey(mbedtls_pk_context &key)
{
    return mbedtls_pk_setup(&key, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) == 0 &&
           mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(key), randomBytes, nullptr) == 0;
}

bool makeCertificate(mbedtls_pk_context &subjectKey, mbedtls_pk_context &issuerKey,
                     bool authority, char *output, size_t outputSize)
{
    mbedtls_x509write_cert writer;
    mbedtls_mpi serial;
    mbedtls_x509write_crt_init(&writer);
    mbedtls_mpi_init(&serial);
    uint8_t serialBytes[16];
    randomBytes(nullptr, serialBytes, sizeof(serialBytes));
    serialBytes[0] &= 0x7f;
    serialBytes[0] |= 1;
    const char *caName = "CN=ExpressLRS RX Local CA";
    const char *name = authority ? caName : "CN=ExpressLRS RX";
    mbedtls_x509write_crt_set_version(&writer, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&writer, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&writer, &subjectKey);
    mbedtls_x509write_crt_set_issuer_key(&writer, &issuerKey);

    bool ok = mbedtls_mpi_read_binary(&serial, serialBytes, sizeof(serialBytes)) == 0 &&
              mbedtls_x509write_crt_set_serial(&writer, &serial) == 0 &&
              mbedtls_x509write_crt_set_subject_name(&writer, name) == 0 &&
              mbedtls_x509write_crt_set_issuer_name(&writer, caName) == 0 &&
              mbedtls_x509write_crt_set_validity(&writer, "20200101000000", "20400101000000") == 0 &&
              mbedtls_x509write_crt_set_basic_constraints(&writer, authority ? 1 : 0, authority ? 0 : -1) == 0 &&
              mbedtls_x509write_crt_set_key_usage(&writer, authority
                  ? MBEDTLS_X509_KU_KEY_CERT_SIGN | MBEDTLS_X509_KU_CRL_SIGN
                  : MBEDTLS_X509_KU_DIGITAL_SIGNATURE) == 0 &&
              mbedtls_x509write_crt_set_subject_key_identifier(&writer) == 0 &&
              mbedtls_x509write_crt_set_authority_key_identifier(&writer) == 0;
    if (ok && !authority)
    {
        // DER GeneralNames containing IP address 10.0.0.1.
        static const uint8_t san[] = {0x30, 0x06, 0x87, 0x04, 10, 0, 0, 1};
        static const uint8_t serverAuth[] = {0x30, 0x0a, 0x06, 0x08, 0x2b, 0x06, 0x01, 0x05, 0x05, 0x07, 0x03, 0x01};
        ok = mbedtls_x509write_crt_set_extension(&writer, MBEDTLS_OID_SUBJECT_ALT_NAME,
                 MBEDTLS_OID_SIZE(MBEDTLS_OID_SUBJECT_ALT_NAME), 0, san, sizeof(san)) == 0 &&
             mbedtls_x509write_crt_set_extension(&writer, MBEDTLS_OID_EXTENDED_KEY_USAGE,
                 MBEDTLS_OID_SIZE(MBEDTLS_OID_EXTENDED_KEY_USAGE), 0, serverAuth, sizeof(serverAuth)) == 0;
    }
    if (ok)
        ok = mbedtls_x509write_crt_pem(&writer, reinterpret_cast<uint8_t *>(output), outputSize,
                                       randomBytes, nullptr) == 0;
    mbedtls_mpi_free(&serial);
    mbedtls_x509write_crt_free(&writer);
    return ok;
}
}

namespace WmRxCertificate
{
bool load()
{
    nvs_handle_t handle;
    if (nvs_open("wmrxws", NVS_READONLY, &handle) != ESP_OK)
        return false;
    size_t size = sizeof(credentials);
    const bool ok = nvs_get_blob(handle, "certs", &credentials, &size) == ESP_OK &&
                    size == sizeof(credentials) && valid(credentials);
    nvs_close(handle);
    if (!ok)
        std::memset(&credentials, 0, sizeof(credentials));
    return ok;
}

bool generate()
{
    if (load())
        return true;
    mbedtls_pk_context ca;
    mbedtls_pk_context server;
    mbedtls_pk_init(&ca);
    mbedtls_pk_init(&server);
    Credentials generated{};
    bool ok = generateKey(ca) && generateKey(server) &&
              makeCertificate(ca, ca, true, generated.authority, sizeof(generated.authority)) &&
              makeCertificate(server, ca, false, generated.certificate, sizeof(generated.certificate)) &&
              mbedtls_pk_write_key_pem(&server, reinterpret_cast<uint8_t *>(generated.privateKey),
                                       sizeof(generated.privateKey)) == 0;
    if (ok)
    {
        generated.version = Version;
        nvs_handle_t handle;
        ok = nvs_open("wmrxws", NVS_READWRITE, &handle) == ESP_OK;
        if (ok)
        {
            ok = nvs_set_blob(handle, "certs", &generated, sizeof(generated)) == ESP_OK &&
                 nvs_commit(handle) == ESP_OK;
            nvs_close(handle);
        }
        if (ok)
            credentials = generated;
    }
    mbedtls_platform_zeroize(&generated, sizeof(generated));
    mbedtls_pk_free(&server);
    mbedtls_pk_free(&ca);
    return ok;
}

const char *authority() { return credentials.authority; }
const char *certificate() { return credentials.certificate; }
const char *privateKey() { return credentials.privateKey; }
}
#endif
