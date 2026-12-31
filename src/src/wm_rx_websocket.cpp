#if defined(WMEXTENSION) && defined(WMESPNOW) && defined(WMRX_WEBSOCKET) && \
    defined(TARGET_RX) && !defined(WMESPNOW_SLAVE) && defined(PLATFORM_ESP32)

#include "wm_rx_websocket.h"

#include <atomic>
#include <cstdio>
#include <cstring>
#include <set>
#include <WiFi.h>
#include <esp_https_server.h>
#include <mbedtls/platform_util.h>

#include "CRSFParser.h"
#include "CRSFRouter.h"
#include "EspNowProtocol.h"
#include "FIFO.h"
#include "OTA.h"
#include "RXEndpoint.h"
#include "WmRxCertificate.h"
#include "WmRxWebSocketSettings.h"
#include "device.h"
#include "rx-serial/devSerialIO.h"
#include "rx_espnow.h"
#include "wm_rx_output.h"
#include "wm_rx_websocket_failure.h"
#include "wm_rx_websocket_origin.h"

#ifndef WMRX_WEBSOCKET_ORIGIN
#define WMRX_WEBSOCKET_ORIGIN "https://wimalopaan.github.io"
#endif

extern RXEndpoint crsfReceiver;
extern bool webserverPreventAutoStart;

namespace
{
class SocketConnector final : public CRSFConnector
{
public:
    void forwardMessage(const crsf_header_t *message) override;
    void clearOrigins()
    {
        for (auto address : origins)
            removeDevice(address);
        origins.clear();
    }
    void remember(crsf_addr_e address) { origins.insert(address); }
private:
    std::set<crsf_addr_e> origins;
};

SocketConnector socketConnector;
CRSFParser parser(false, true);
FIFO<2048> incoming;
FIFO<2048> outgoing;
httpd_handle_t server = nullptr;
std::atomic<int> socketFd{-1};
std::atomic<uint32_t> generation{0};
WmRxWebSocketFailure failedGeneration;
std::atomic<bool> sendQueued{false};
uint32_t processedGeneration = 0;

void failSession(uint32_t session)
{
    failedGeneration.mark(session);
}

bool enqueue(FIFO<2048> &fifo, uint32_t session, const uint8_t *data, size_t size)
{
    if (!data || !size || size > 255)
        return false;
    fifo.lock();
    const bool available = fifo.available(1 + sizeof(session) + size);
    if (available)
    {
        fifo.push(uint8_t(size));
        fifo.pushBytes(reinterpret_cast<const uint8_t *>(&session), sizeof(session));
        fifo.pushBytes(data, size);
    }
    fifo.unlock();
    return available;
}

bool dequeue(FIFO<2048> &fifo, uint32_t &session, uint8_t *data, size_t &size)
{
    fifo.lock();
    if (!fifo.size())
    {
        fifo.unlock();
        return false;
    }
    size = fifo.pop();
    fifo.popBytes(reinterpret_cast<uint8_t *>(&session), sizeof(session));
    fifo.popBytes(data, size);
    fifo.unlock();
    return true;
}

void sendWork(void *)
{
    uint8_t data[255];
    uint32_t session;
    size_t size;
    for (unsigned count = 0; count < 16 && dequeue(outgoing, session, data, size); ++count)
    {
        const int fd = socketFd.load();
        if (fd < 0 || session != generation.load())
            continue;
        httpd_ws_frame_t frame{};
        frame.type = HTTPD_WS_TYPE_BINARY;
        frame.payload = data;
        frame.len = size;
        if (httpd_ws_send_frame_async(server, fd, &frame) != ESP_OK)
        {
            failSession(session);
            break;
        }
    }
    sendQueued.store(false);
    outgoing.lock();
    const bool more = outgoing.size() != 0;
    outgoing.unlock();
    if (more && !sendQueued.exchange(true) && httpd_queue_work(server, sendWork, nullptr) != ESP_OK)
    {
        sendQueued.store(false);
        failSession(generation.load());
    }
}

void SocketConnector::forwardMessage(const crsf_header_t *message)
{
    if (socketFd.load() < 0 || !WmRxOutput::webSocketControlPaired())
        return;
    const auto *bytes = reinterpret_cast<const uint8_t *>(message);
    const size_t size = size_t(message->frame_size) + 2;
    if (!EspNowProtocol::validFrame(bytes, size))
        return;
    const uint32_t session = generation.load();
    if (!enqueue(outgoing, session, bytes, size))
    {
        failSession(session);
        return;
    }
}

esp_err_t websocketHandler(httpd_req_t *request)
{
    const int fd = httpd_req_to_sockfd(request);
    if (request->method == HTTP_GET)
    {
        char origin[128];
        if (httpd_req_get_hdr_value_str(request, "Origin", origin, sizeof(origin)) != ESP_OK ||
            !wmRxWebSocketOriginAllowed(origin, WMRX_WEBSOCKET_ORIGIN))
            return ESP_FAIL;
        if (socketFd.load() >= 0 || !WmRxOutput::connectWebSocket(generation.load() + 1))
            return ESP_FAIL;
        generation.fetch_add(1);
        socketFd.store(fd);
        return ESP_OK;
    }
    if (fd != socketFd.load())
        return ESP_FAIL;
    httpd_ws_frame_t frame{};
    if (httpd_ws_recv_frame(request, &frame, 0) != ESP_OK)
        return ESP_FAIL;
    if (frame.type != HTTPD_WS_TYPE_BINARY || frame.fragmented || frame.len == 0 || frame.len > 255)
        return ESP_FAIL;
    uint8_t data[255];
    frame.payload = data;
    if (httpd_ws_recv_frame(request, &frame, sizeof(data)) != ESP_OK)
        return ESP_FAIL;
    if (!enqueue(incoming, generation.load(), data, frame.len))
        return ESP_FAIL;
    return ESP_OK;
}

void handleFrame(const crsf_header_t *message)
{
    const size_t size = size_t(message->frame_size) + 2;
    const auto *bytes = reinterpret_cast<const uint8_t *>(message);
    if (!WmRxOutput::webSocketControlPaired() || !EspNowProtocol::validFrame(bytes, size))
        return;
    if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_PACKED
#if defined(WMCRSF_CHAN_EXT)
        || message->type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED
#endif
    )
    {
        EspNowProtocol::Frame frame{};
        frame.size = size;
        frame.channelMask = 0xffff;
        std::memcpy(frame.data.data(), bytes, size);
        uint32_t channels[EspNowProtocol::RcChannels];
        const bool armed = EspNowProtocol::unpackChannels(frame, channels);
#if defined(WMCRSF_CHAN_EXT)
        if (message->type == CRSF_FRAMETYPE_RC_CHANNELS_EXTENDED)
            WmRxOutput::setWebSocketExtraChannels(channels, micros());
        else
#endif
        if (WmRxOutput::setWebSocketChannels(channels, armed, micros()))
            devicesTriggerEvent(EVENT_ARM_FLAG_CHANGED);
        if (WmRxOutput::bridgeActive())
            sendImmediateBridgeRC();
        return;
    }
    if (message->type >= CRSF_FRAMETYPE_DEVICE_PING)
    {
        const auto *extended = reinterpret_cast<const crsf_ext_header_t *>(message);
        if (extended->orig_addr >= EspNowProtocol::SlaveAddressBase &&
            extended->orig_addr < EspNowProtocol::SlaveAddressBase + EspNowProtocol::MaxSlaves)
            return;
        socketConnector.remember(static_cast<crsf_addr_e>(extended->orig_addr));
        WmRxOutput::addWebSocketOrigin(extended->orig_addr);
        if (message->type == CRSF_FRAMETYPE_COMMAND && message->frame_size >= CRSF_EXT_FRAME_SIZE(3) &&
            extended->payload[0] == CRSF_COMMAND_SUBCMD_RX && extended->payload[1] == CRSF_COMMAND_MODEL_SELECT_ID)
        {
            WmRxOutput::setWebSocketModel(extended->payload[2]);
            return;
        }
        if (message->type == CRSF_FRAMETYPE_COMMAND && message->frame_size >= CRSF_EXT_FRAME_SIZE(2) &&
            extended->payload[0] == CRSF_COMMAND_CC &&
            (extended->dest_addr == CRSF_ADDRESS_CRSF_RECEIVER || extended->dest_addr == CRSF_ADDRESS_BROADCAST))
        {
            const uint8_t payloadSize = message->frame_size - 4;
            const uint8_t command = extended->payload[1];
            const unsigned expected = command == CRSF_SUBCMD_CC_SETCHANNEL ? 2 + CRSF_EXTRA_CHANNELS :
                                      command == CRSF_SUBCMD_CC_SETCHANNEL_EXT ? 3 + CRSF_EXTRA_CHANNELS : 0;
            if (!expected || payloadSize < expected)
                return;
            uint32_t channels[CRSF_NUM_CHANNELS + CRSF_EXTRA_CHANNELS]{};
            crsfReceiver.decodeBridgeChannels(extended->payload, payloadSize, channels);
            WmRxOutput::setWebSocketExtraChannels(channels + CRSF_NUM_CHANNELS, micros());
            if (extended->dest_addr == CRSF_ADDRESS_BROADCAST)
                espNow.forwardMessage(message);
            if (WmRxOutput::bridgeActive())
                sendImmediateBridgeRC();
            return;
        }
    }
    crsfRouter.processMessage(&socketConnector, message);
}

void closeSession()
{
    const int fd = socketFd.exchange(-1);
    if (fd < 0)
        return;
    if (fd >= 0 && server)
        httpd_sess_trigger_close(server, fd);
    WmRxOutput::disconnectWebSocket();
    socketConnector.clearOrigins();
    parser.Reset();
    devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
}
}

namespace WmRxWebSocket
{
CRSFConnector *connector() { return &socketConnector; }

bool start(uint8_t channel)
{
    if (server)
        return true;
    char password[WmRxWebSocketSettings::MaxPasswordLength + 1]{};
    if (!WmRxWebSocketSettings::readPassword(password, sizeof(password)) || !WmRxCertificate::load())
        return false;
    char ssid[32];
    uint8_t mac[6];
    WiFi.macAddress(mac);
    std::snprintf(ssid, sizeof(ssid), "ELRS-WSS-%02X%02X%02X", mac[3], mac[4], mac[5]);
    const IPAddress ip(10, 0, 0, 1);
    const IPAddress mask(255, 255, 255, 0);
    const bool ap = WiFi.mode(WIFI_AP_STA) && WiFi.softAPConfig(ip, ip, mask) &&
                    WiFi.softAP(ssid, password, channel, false, 1);
    mbedtls_platform_zeroize(password, sizeof(password));
    if (!ap)
    {
        WiFi.softAPdisconnect(true);
        return false;
    }
    httpd_ssl_config_t config = HTTPD_SSL_CONFIG_DEFAULT();
    config.cacert_pem = reinterpret_cast<const uint8_t *>(WmRxCertificate::certificate());
    config.cacert_len = std::strlen(WmRxCertificate::certificate()) + 1;
    config.prvtkey_pem = reinterpret_cast<const uint8_t *>(WmRxCertificate::privateKey());
    config.prvtkey_len = std::strlen(WmRxCertificate::privateKey()) + 1;
    if (httpd_ssl_start(&server, &config) != ESP_OK)
    {
        server = nullptr;
        WiFi.softAPdisconnect(true);
        return false;
    }
    httpd_uri_t uri{};
    uri.uri = "/crsf";
    uri.method = HTTP_GET;
    uri.handler = websocketHandler;
    uri.is_websocket = true;
    if (httpd_register_uri_handler(server, &uri) != ESP_OK)
    {
        stop();
        return false;
    }
    return true;
}

void stop()
{
    if (!server)
        return;
    closeSession();
    if (server)
    {
        httpd_ssl_stop(server);
        server = nullptr;
    }
    closeSession();
    WiFi.softAPdisconnect(true);
    incoming.lock();
    incoming.flush();
    incoming.unlock();
    outgoing.lock();
    outgoing.flush();
    outgoing.unlock();
    sendQueued.store(false);
    failedGeneration.reset();
}

void poll()
{
    const int fd = socketFd.load();
    if (fd < 0)
        return;
    const uint32_t current = generation.load();
    if (failedGeneration.affects(current) || WmRxOutput::webSocketTimedOut(micros()) ||
        httpd_ws_get_fd_info(server, fd) != HTTPD_WS_CLIENT_WEBSOCKET)
    {
        closeSession();
        return;
    }
    if (processedGeneration != current)
    {
        webserverPreventAutoStart = true;
        socketConnector.clearOrigins();
        parser.Reset();
        processedGeneration = current;
        devicesTriggerEvent(EVENT_CONNECTION_CHANGED);
        return;
    }
    outgoing.lock();
    const bool more = outgoing.size() != 0;
    outgoing.unlock();
    if (more && !sendQueued.exchange(true) && httpd_queue_work(server, sendWork, nullptr) != ESP_OK)
    {
        sendQueued.store(false);
        failSession(current);
    }
    uint8_t data[255];
    uint32_t session;
    size_t size;
    for (unsigned i = 0; i < 16 && dequeue(incoming, session, data, size); ++i)
        if (session == current)
            parser.processBytes(&socketConnector, data, size, handleFrame);
}
}
#endif
