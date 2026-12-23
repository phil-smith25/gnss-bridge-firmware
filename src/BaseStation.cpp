#include "BaseStation.h"
#include "BridgeConfig.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <stdarg.h>

extern "C" {
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

namespace {

constexpr int64_t CASTER_RETRY_US   = 10 * 1000000LL; // between ANY two caster attempts
constexpr int64_t WIFI_RETRY_US     = 5 * 1000000LL;
constexpr int64_t SOCKET_CHECK_US   = 1 * 1000000LL;
constexpr int64_t STATS_INTERVAL_US = 3 * 1000000LL;
constexpr int     CONNECT_TIMEOUT_S = 5;
constexpr int     REPLY_TIMEOUT_S   = 5;
// A send blocks only while the TCP send queue is full; give a slow path to
// the caster time to drain rather than dropping the stream at the first
// hiccup (3 s was too short in practice). Keepalive catches dead links.
constexpr int     SEND_TIMEOUT_S    = 15;
// Flush a partly-received burst anyway after this long / this much.
constexpr int64_t MAX_PENDING_AGE_US = 250 * 1000;
constexpr size_t  FLUSH_THRESHOLD    = 2048;

// rtk2go's recommended ceiling for a base stream; above this it may ban.
constexpr uint32_t MAX_SAFE_BYTES_PER_SEC = 1500;

} // namespace

BaseStation::BaseStation(const RoleConfig& config)
    : m_config(config)
    , m_socket(-1)
    , m_lastCasterAttemptUs(0)
    , m_lastWifiAttemptUs(0)
    , m_lastSocketCheckUs(0)
    , m_lastStatsUs(0)
    , m_wifiUp(false)
    , m_wifiStarted(false)
    , m_bytesIn(0)
    , m_bytesOut(0)
    , m_bytesDropped(0)
    , m_totalOut(0)
    , m_casterDrops(0)
    , m_casterFailures(0)
    , m_streamingSinceUs(0)
    , m_wifiDrops(0)
    , m_lastWifiReason(0)
    , m_lastProblem{}
    , m_pendingLength(0)
    , m_pendingSinceUs(0)
{
}

void BaseStation::noteProblem(const char* format, ...)
{
    va_list args;
    va_start(args, format);
    vsnprintf(m_lastProblem, sizeof(m_lastProblem), format, args);
    va_end(args);
}

bool BaseStation::begin()
{
    if (m_config.wifiSsid[0] == '\0' || m_config.mountpoint[0] == '\0' || m_config.casterHost[0] == '\0') {
        printf("[Base] Missing Wi-Fi SSID, caster host or mountpoint in bridgecfg - reflash with "
               "tools/flash_bridge.py and choose Base station.\r\n");
        return false;
    }
    printf("[Base] GNSS UART %d baud (pins RX %d / TX %d); caster %s:%u/%s; Wi-Fi \"%s\"\r\n",
           m_config.gnssBaud, UBX_RX_PIN, UBX_TX_PIN, m_config.casterHost, m_config.casterPort,
           m_config.mountpoint, m_config.wifiSsid);
    if (!beginUart() || !beginWifi()) return false;
    m_lastStatsUs = esp_timer_get_time();
    return true;
}

bool BaseStation::beginUart()
{
    uart_config_t uartConfig{};
    uartConfig.baud_rate = m_config.gnssBaud;
    uartConfig.data_bits = UART_DATA_8_BITS;
    uartConfig.parity = UART_PARITY_DISABLE;
    uartConfig.stop_bits = UART_STOP_BITS_1;
    uartConfig.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uartConfig.source_clk = UART_SCLK_DEFAULT;

    // Same UART and pins as the rover's UBX port. The RX buffer is large
    // (8 KB, as in the Arduino sketch) so a slow caster connect doesn't lose
    // data - though stale data is flushed on (re)connect anyway.
    if (uart_param_config(UBX_UART, &uartConfig) != ESP_OK ||
        uart_set_pin(UBX_UART, UBX_TX_PIN, UBX_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
        uart_driver_install(UBX_UART, 8192, 0, 0, nullptr, 0) != ESP_OK) {
        printf("[Base] ERROR: GNSS UART setup failed\r\n");
        return false;
    }
    return true;
}

bool BaseStation::beginWifi()
{
    if (esp_netif_init() != ESP_OK) return false;
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t initConfig = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&initConfig) != ESP_OK) {
        printf("[Base] ERROR: esp_wifi_init failed\r\n");
        return false;
    }
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &onWifiEvent, this, nullptr);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &onWifiEvent, this, nullptr);

    wifi_config_t wifiConfig{};
    strncpy(reinterpret_cast<char*>(wifiConfig.sta.ssid), m_config.wifiSsid, sizeof(wifiConfig.sta.ssid));
    strncpy(reinterpret_cast<char*>(wifiConfig.sta.password), m_config.wifiPassword,
            sizeof(wifiConfig.sta.password));
    // Accept open networks if no password was given; otherwise WPA2 or better.
    wifiConfig.sta.threshold.authmode = m_config.wifiPassword[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK ||
        esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_STA, &wifiConfig) != ESP_OK ||
        esp_wifi_start() != ESP_OK) {
        printf("[Base] ERROR: Wi-Fi start failed\r\n");
        return false;
    }
    // Keep the radio awake: modem sleep adds latency to every RTCM upload.
    esp_wifi_set_ps(WIFI_PS_NONE);
    printf("[Base] Connecting to Wi-Fi \"%s\"...\r\n", m_config.wifiSsid);
    return true;
}

void BaseStation::onWifiEvent(void* arg, esp_event_base_t base, int32_t id, void* data)
{
    auto* self = static_cast<BaseStation*>(arg);
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        self->m_wifiStarted = true;
        self->m_lastWifiAttemptUs = esp_timer_get_time();
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        // Reconnection is paced from update(), not retried here in a tight loop.
        auto* info = static_cast<wifi_event_sta_disconnected_t*>(data);
        const int reason = info ? info->reason : -1;
        self->m_lastWifiReason = reason;
        if (self->m_wifiUp.exchange(false)) {
            self->m_wifiDrops++;
            printf("[Base] Wi-Fi lost (reason %d); reconnecting in the background\r\n", reason);
        } else {
            printf("[Base] Wi-Fi connect failed (reason %d)\r\n", reason);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        auto* event = static_cast<ip_event_got_ip_t*>(data);
        printf("[Base] Wi-Fi OK, IP " IPSTR "\r\n", IP2STR(&event->ip_info.ip));
        self->m_wifiUp = true;
    }
}

void BaseStation::update()
{
    const int64_t now = esp_timer_get_time();

    // Wi-Fi: retry every WIFI_RETRY_US while down.
    if (m_wifiStarted && !m_wifiUp && now - m_lastWifiAttemptUs >= WIFI_RETRY_US) {
        m_lastWifiAttemptUs = now;
        esp_wifi_connect();
    }
    if (!m_wifiUp && m_socket >= 0) closeCaster("Wi-Fi down");

    // Caster: (re)connect, paced.
    if (m_wifiUp && m_socket < 0 &&
        (m_lastCasterAttemptUs == 0 || now - m_lastCasterAttemptUs >= CASTER_RETRY_US)) {
        connectCaster();
    }

    // Stream: F9P -> caster. Data read while the caster is down is discarded
    // (stale corrections are useless to a rover).
    int bytesRead = uart_read_bytes(UBX_UART, m_buffer, sizeof(m_buffer), pdMS_TO_TICKS(10));
    if (bytesRead > 0) {
        m_bytesIn += static_cast<uint32_t>(bytesRead);
        if (m_socket >= 0) {
            queueForCaster(m_buffer, static_cast<size_t>(bytesRead));
        } else {
            m_bytesDropped += static_cast<uint32_t>(bytesRead);
        }
    }
    // Send when the burst is over (a 10 ms quiet UART), or it's big/old.
    if (m_pendingLength > 0 &&
        (bytesRead <= 0 || m_pendingLength >= FLUSH_THRESHOLD ||
         esp_timer_get_time() - m_pendingSinceUs >= MAX_PENDING_AGE_US)) {
        flushToCaster();
    }

    if (m_socket >= 0 && now - m_lastSocketCheckUs >= SOCKET_CHECK_US) {
        m_lastSocketCheckUs = now;
        checkCasterSocket();
    }

    if (now - m_lastStatsUs >= STATS_INTERVAL_US) printStats();
}

void BaseStation::connectCaster()
{
    m_lastCasterAttemptUs = esp_timer_get_time();
    printf("[Base] Connecting to caster %s:%u...\r\n", m_config.casterHost, m_config.casterPort);

    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* result = nullptr;
    char port[8];
    snprintf(port, sizeof(port), "%u", m_config.casterPort);
    if (getaddrinfo(m_config.casterHost, port, &hints, &result) != 0 || !result) {
        printf("[Base] Caster DNS lookup failed; next try in %llds\r\n", CASTER_RETRY_US / 1000000);
        m_casterFailures++;
        noteProblem("DNS lookup of %s failed", m_config.casterHost);
        return;
    }

    int sock = socket(result->ai_family, result->ai_socktype, result->ai_protocol);
    if (sock < 0) {
        freeaddrinfo(result);
        return;
    }

    // Connect with a timeout: non-blocking connect + select.
    int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    int rc = connect(sock, result->ai_addr, result->ai_addrlen);
    freeaddrinfo(result);
    if (rc != 0 && errno == EINPROGRESS) {
        fd_set writable;
        FD_ZERO(&writable);
        FD_SET(sock, &writable);
        timeval timeout{CONNECT_TIMEOUT_S, 0};
        int soError = 0;
        socklen_t len = sizeof(soError);
        rc = (select(sock + 1, nullptr, &writable, nullptr, &timeout) == 1 &&
              getsockopt(sock, SOL_SOCKET, SO_ERROR, &soError, &len) == 0 && soError == 0) ? 0 : -1;
    }
    fcntl(sock, F_SETFL, flags);
    if (rc != 0) {
        printf("[Base] Caster connect failed; next try in %llds\r\n", CASTER_RETRY_US / 1000000);
        close(sock);
        m_casterFailures++;
        noteProblem("TCP connect to caster failed");
        return;
    }

    int noDelay = 1; // push RTCM out immediately rather than batching it
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
    timeval sendTimeout{SEND_TIMEOUT_S, 0};
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &sendTimeout, sizeof(sendTimeout));
    // TCP keepalive: notice a connection that died silently (e.g. the router
    // dropped it) within ~25 s instead of waiting for a send to time out.
    int keepAlive = 1, keepIdle = 10, keepInterval = 5, keepCount = 3;
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &keepAlive, sizeof(keepAlive));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &keepIdle, sizeof(keepIdle));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepInterval, sizeof(keepInterval));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &keepCount, sizeof(keepCount));
    timeval replyTimeout{REPLY_TIMEOUT_S, 0};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &replyTimeout, sizeof(replyTimeout));

    // NTRIP v1 SOURCE login. The caster answers with one line: "ICY 200 OK"
    // on success, or an error such as "ERROR - Bad Password".
    char request[256];
    int requestLength = snprintf(request, sizeof(request),
                                 "SOURCE %s /%s\r\nSource-Agent: NTRIP GNSS_Bridge/%s\r\n\r\n",
                                 m_config.sourcePassword, m_config.mountpoint, FIRMWARE_VERSION);
    m_socket = sock;
    if (requestLength <= 0 || requestLength >= static_cast<int>(sizeof(request)) ||
        !sendAll(reinterpret_cast<const uint8_t*>(request), static_cast<size_t>(requestLength))) {
        closeCaster(nullptr);
        m_casterFailures++;
        noteProblem("couldn't send the login");
        return;
    }

    char reply[128];
    size_t replyLength = 0;
    while (replyLength < sizeof(reply) - 1) {
        int n = recv(sock, reply + replyLength, sizeof(reply) - 1 - replyLength, 0);
        if (n <= 0) break;
        replyLength += static_cast<size_t>(n);
        reply[replyLength] = '\0';
        if (strstr(reply, "\r\n")) break;
    }
    reply[replyLength] = '\0';
    char* lineEnd = strpbrk(reply, "\r\n");
    if (lineEnd) *lineEnd = '\0';

    if (strstr(reply, " 200") == nullptr) {
        printf("[Base] Caster refused the upload: \"%s\"; next try in %llds\r\n",
               replyLength ? reply : "(no reply)", CASTER_RETRY_US / 1000000);
        closeCaster(nullptr);
        m_casterFailures++;
        noteProblem("caster refused: %s", replyLength ? reply : "(no reply)");
        return;
    }

    // Drop RTCM that queued up while offline; the caster only wants live data.
    uart_flush_input(UBX_UART);
    m_streamingSinceUs = esp_timer_get_time();
    printf("[Base] Caster accepted the upload (%s) - streaming to /%s\r\n", reply, m_config.mountpoint);
}

void BaseStation::queueForCaster(const uint8_t* data, size_t length)
{
    while (length > 0) {
        if (m_pendingLength == sizeof(m_pending)) {
            flushToCaster();
            if (m_socket < 0) { // the flush failed and closed the connection
                m_bytesDropped += static_cast<uint32_t>(length);
                return;
            }
        }
        if (m_pendingLength == 0) m_pendingSinceUs = esp_timer_get_time();
        const size_t room = sizeof(m_pending) - m_pendingLength;
        const size_t chunk = length < room ? length : room;
        memcpy(m_pending + m_pendingLength, data, chunk);
        m_pendingLength += chunk;
        data += chunk;
        length -= chunk;
    }
}

void BaseStation::flushToCaster()
{
    const size_t length = m_pendingLength;
    m_pendingLength = 0;
    if (length == 0) return;
    if (m_socket >= 0 && sendAll(m_pending, length)) {
        m_bytesOut += static_cast<uint32_t>(length);
        m_totalOut += length;
    } else {
        m_bytesDropped += static_cast<uint32_t>(length);
    }
}

void BaseStation::closeCaster(const char* reason)
{
    if (m_socket < 0) return;
    close(m_socket);
    m_socket = -1;
    m_bytesDropped += static_cast<uint32_t>(m_pendingLength);
    m_pendingLength = 0;
    if (m_streamingSinceUs != 0) {
        m_casterDrops++;
        noteProblem("%s after %llds streaming", reason ? reason : "closed",
                    (esp_timer_get_time() - m_streamingSinceUs) / 1000000);
        m_streamingSinceUs = 0;
    }
    if (reason) {
        printf("[Base] Caster connection closed (%s); next try in at most %llds\r\n",
               reason, CASTER_RETRY_US / 1000000);
    }
}

bool BaseStation::sendAll(const uint8_t* data, size_t length)
{
    while (length > 0) {
        int sent = send(m_socket, data, length, 0);
        if (sent <= 0) {
            const int error = sent == 0 ? 0 : errno;
            char reason[48];
            snprintf(reason, sizeof(reason), "%s (errno %d)",
                     error == EAGAIN || error == EWOULDBLOCK ? "send timed out" : "send failed", error);
            closeCaster(reason);
            return false;
        }
        data += sent;
        length -= static_cast<size_t>(sent);
    }
    return true;
}

void BaseStation::checkCasterSocket()
{
    // A caster doesn't send anything after "ICY 200 OK"; a 0-byte read means it
    // closed the connection (e.g. kicked us), which a send may not notice soon.
    uint8_t scratch[64];
    int n = recv(m_socket, scratch, sizeof(scratch), MSG_DONTWAIT);
    if (n == 0) closeCaster("caster hung up");
    else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) closeCaster("socket error");
}

void BaseStation::printStats()
{
    const int64_t now = esp_timer_get_time();
    const float seconds = static_cast<float>(now - m_lastStatsUs) / 1e6f;
    m_lastStatsUs = now;
    const float outRate = seconds > 0 ? m_bytesOut / seconds : 0;

    int rssi = 0;
    wifi_ap_record_t ap{};
    if (m_wifiUp && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;

    printf("[Stats] BASE wifi=%s", m_wifiUp ? "UP" : "DOWN");
    if (m_wifiUp) printf("(%ddBm)", rssi);
    printf(" caster=%s", m_socket >= 0 ? "UP" : "DOWN");
    if (m_streamingSinceUs) printf("(%llds)", (now - m_streamingSinceUs) / 1000000);
    printf(" | in=%.0f B/s out=%.0f B/s dropped=%lu total_out=%llu%s\r\n",
           seconds > 0 ? m_bytesIn / seconds : 0, outRate,
           static_cast<unsigned long>(m_bytesDropped), static_cast<unsigned long long>(m_totalOut),
           outRate > MAX_SAFE_BYTES_PER_SEC ? "  ** OVER rtk2go's ~1500 B/s ceiling - trim RTCM messages **" : "");
    if (m_casterDrops || m_casterFailures || m_wifiDrops) {
        printf("        history: caster drops=%lu failed attempts=%lu | wifi drops=%lu (last reason %d) | last problem: %s\r\n",
               static_cast<unsigned long>(m_casterDrops), static_cast<unsigned long>(m_casterFailures),
               static_cast<unsigned long>(m_wifiDrops.load()), m_lastWifiReason.load(),
               m_lastProblem[0] ? m_lastProblem : "-");
    }
    m_bytesIn = 0;
    m_bytesOut = 0;
    m_bytesDropped = 0;
}
