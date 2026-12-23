#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "esp_log.h"
#include "Bridge.h"
#include "BridgeConfig.h" // Ensures shared configurations match Transport.cpp
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"

static const char *TAG = "Bridge";

// Monotonic milliseconds for the uplink router's stall timer (wraps after
// ~49 days, which the router handles).
static uint32_t nowMs() {
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

Bridge::Bridge()
    : m_transport()
    , m_bleBridge(this)
    , m_ubxQueue(static_cast<size_t>(UBX_QUEUE_SIZE))       // Explicitly cast to size_t to match CircularQueue
    , m_rtcmQueue(static_cast<size_t>(RTCM_QUEUE_SIZE))     // Explicitly cast to size_t to match CircularQueue
    , m_ubxCmdQueue(static_cast<size_t>(UBX_CMD_QUEUE_SIZE))
    , m_ubxBytesIn(0)
    , m_ubxBytesOut(0)
    , m_ubxBytesDropped(0)
    , m_rtcmBytesIn(0)
    , m_rtcmBytesOut(0)
    , m_ubxCmdBytesIn(0)
    , m_ubxCmdBytesOut(0)
    , m_lastStatsUs(0)
    , m_ubxSampleLen(0)
    , m_uplinkRouter(*this)
    , m_uplinkMutex(xSemaphoreCreateMutex())
{
}

Bridge::~Bridge() = default;

bool Bridge::begin()
{
    if (!m_transport.begin()) {
        ESP_LOGE(TAG, "Transport layer failed to initialize!");
        return false;
    }

    if (!m_bleBridge.begin()) {
        ESP_LOGE(TAG, "BLE stack setup failed!");
        return false;
    }

    ESP_LOGI(TAG, "Internal state machines online.");
    m_lastStatsUs = esp_timer_get_time();
    return true;
}

void Bridge::update()
{
    constexpr size_t BUFFER_SIZE = 256; 

    // ==========================================
    // 1. READ FROM UART -> PUSH TO YOUR QUEUE
    // ==========================================
    // Block natively for up to 10ms waiting for data.
    // This allows the OS to yield CPU and satisfies the Watchdog.
    // Reads up to UBX_READ_CHUNK per pass (v1.1.4; was 256): a pass that's
    // slowed by BLE work must not cap throughput - at 256 B per pass, ~11
    // passes/s capped the stream at ~2.9 KB/s and the receiver's excess
    // overflowed the UART buffer uncounted. The buffer is a member, not on
    // the 4 KB task stack.
    int bytesRead = uart_read_bytes(UBX_UART, m_uartRxBuffer, sizeof(m_uartRxBuffer), pdMS_TO_TICKS(10));

    if (bytesRead > 0)
    {
        // Push incoming F9P UART stream directly into the circular queue
        if (!m_ubxQueue.pushBuffer(m_uartRxBuffer, static_cast<size_t>(bytesRead)))
        {
            // Queue full: BLE isn't keeping up, and this read is lost.
            m_ubxBytesDropped += static_cast<uint32_t>(bytesRead);
        }
        m_ubxBytesIn += static_cast<uint32_t>(bytesRead);

        if (m_ubxSampleLen == 0)
        {
            m_ubxSampleLen = static_cast<size_t>(bytesRead) < sizeof(m_ubxSample)
                ? static_cast<size_t>(bytesRead)
                : sizeof(m_ubxSample);
            memcpy(m_ubxSample, m_uartRxBuffer, m_ubxSampleLen);
        }
    }

    // ==========================================
    // 2. DRAIN YOUR QUEUE -> SEND TO BLE CLIENT
    // ==========================================
    if (m_bleBridge.isConnected() && m_ubxQueue.available() > 0)
    {
        // Drain up to as much as one read can bring in, so the queue keeps
        // pace with the UART. Stop early if the BLE stack refuses data
        // (out of buffers): more attempts this pass would only drop more.
        uint8_t bleBuffer[BUFFER_SIZE];
        size_t budget = sizeof(m_uartRxBuffer);
        while (budget > 0 && m_ubxQueue.available() > 0)
        {
            const size_t want = budget < sizeof(bleBuffer) ? budget : sizeof(bleBuffer);
            const size_t toPop = m_ubxQueue.popBuffer(bleBuffer, want);
            if (toPop == 0)
            {
                break;
            }
            const size_t sent = m_bleBridge.sendRoverData(bleBuffer, toPop);
            m_ubxBytesOut += static_cast<uint32_t>(sent);
            m_ubxBytesDropped += static_cast<uint32_t>(toPop - sent);
            budget -= toPop;
            if (sent < toPop)
            {
                break;
            }
        }
    }
    else if (!m_bleBridge.isConnected() && m_ubxQueue.available() > 4096)
    {
        // Protect queue memory if no phone is actively draining it
        uint8_t discard[512];
        m_ubxQueue.popBuffer(discard, sizeof(discard));
    }

    // ==========================================
    // 3. DRAIN RTCM QUEUE -> WRITE TO F9P UART
    // ==========================================
    // First let the uplink router release corrections it has been holding
    // while it waited to see whether they were a command, if the stream has
    // gone quiet (a base-station pause). Try-lock only: never stall this
    // loop behind a BLE write; the next pass (<= 10 ms later) will catch it.
    if (m_uplinkMutex != nullptr && xSemaphoreTake(m_uplinkMutex, 0) == pdTRUE)
    {
        m_uplinkRouter.poll(nowMs());
        xSemaphoreGive(m_uplinkMutex);
    }

    // Mirrors steps 1-2 in the other direction: handleUplinkWrite() (NimBLE
    // host task) pushes incoming corrections here; this task drains them out
    // to the F9P so the UART write always happens on the bridge task.
    if (m_rtcmQueue.available() > 0)
    {
        uint8_t rtcmBuffer[BUFFER_SIZE];
        size_t toWrite = m_rtcmQueue.popBuffer(rtcmBuffer, sizeof(rtcmBuffer));
        if (toWrite > 0)
        {
            size_t written = m_transport.write(rtcmBuffer, toWrite);
            m_rtcmBytesOut += static_cast<uint32_t>(written);
        }
    }

    // ==========================================
    // 4. DRAIN UBX CMD QUEUE -> WRITE TO F9P UART (pin 16)
    // ==========================================
    // Config/poll commands routed here by the uplink router. Small and
    // infrequent, but drained the same way as the other two directions for
    // consistency (and so a burst of commands can't block the BLE task).
    if (m_ubxCmdQueue.available() > 0)
    {
        uint8_t cmdBuffer[BUFFER_SIZE];
        size_t toWrite = m_ubxCmdQueue.popBuffer(cmdBuffer, sizeof(cmdBuffer));
        if (toWrite > 0)
        {
            size_t written = m_transport.writeUBX(cmdBuffer, toWrite);
            m_ubxCmdBytesOut += static_cast<uint32_t>(written);
        }
    }

    printStats();
}

void Bridge::handleUplinkWrite(const uint8_t* data, size_t length) {
    if (data == nullptr || length == 0) {
        return;
    }

    // Called from the NimBLE host task on each BLE write. The router splits
    // the stream into RTCM and UBX commands and calls onRTCM()/onUBX(), which
    // only enqueue - the actual transmit to the F9P always happens from the
    // bridge task.
    if (m_uplinkMutex == nullptr) {
        ESP_LOGE(TAG, "uplink mutex missing; dropping %u bytes", static_cast<unsigned>(length));
        return;
    }
    xSemaphoreTake(m_uplinkMutex, portMAX_DELAY);
    m_uplinkRouter.feed(data, length, nowMs());
    xSemaphoreGive(m_uplinkMutex);
}

void Bridge::onRTCM(const uint8_t* data, size_t length) {
    m_rtcmBytesIn += static_cast<uint32_t>(length);
    if (!m_rtcmQueue.pushBuffer(data, length)) {
        ESP_LOGW(TAG, "RTCM queue full; dropping %u bytes", static_cast<unsigned>(length));
    }
}

void Bridge::onUBX(const uint8_t* frame, size_t length) {
    m_ubxCmdBytesIn += static_cast<uint32_t>(length);
    if (!m_ubxCmdQueue.pushBuffer(frame, length)) {
        ESP_LOGW(TAG, "UBX cmd queue full; dropping %u bytes", static_cast<unsigned>(length));
    }
}

void Bridge::printStats()
{
    int64_t now = esp_timer_get_time();
    if (now - m_lastStatsUs < 3000000) // 3 seconds, in microseconds
    {
        return;
    }
    m_lastStatsUs = now;

    printf("[Stats] BLE=%s | UBX F9P->BLE: in=%luB out=%luB dropped=%luB backlog=%uB | RTCM BLE->F9P: in=%luB out=%luB backlog=%uB | CFG BLE->F9P(pin16): in=%luB out=%luB backlog=%uB\r\n",
           m_bleBridge.isConnected() ? "CONNECTED" : "waiting...",
           static_cast<unsigned long>(m_ubxBytesIn),
           static_cast<unsigned long>(m_ubxBytesOut),
           static_cast<unsigned long>(m_ubxBytesDropped),
           static_cast<unsigned int>(m_ubxQueue.available()),
           static_cast<unsigned long>(m_rtcmBytesIn),
           static_cast<unsigned long>(m_rtcmBytesOut),
           static_cast<unsigned int>(m_rtcmQueue.available()),
           static_cast<unsigned long>(m_ubxCmdBytesIn),
           static_cast<unsigned long>(m_ubxCmdBytesOut),
           static_cast<unsigned int>(m_ubxCmdQueue.available()));

    if (m_ubxSampleLen > 0)
    {
        char hex[16 * 3 + 1];
        char ascii[16 + 1];
        size_t hi = 0;
        for (size_t i = 0; i < m_ubxSampleLen; i++)
        {
            hi += static_cast<size_t>(snprintf(hex + hi, sizeof(hex) - hi, "%02X ", m_ubxSample[i]));
            ascii[i] = (m_ubxSample[i] >= 0x20 && m_ubxSample[i] < 0x7F) ? static_cast<char>(m_ubxSample[i]) : '.';
        }
        ascii[m_ubxSampleLen] = '\0';
        printf("[Stats] F9P raw sample (%uB): %s | \"%s\"\r\n",
               static_cast<unsigned int>(m_ubxSampleLen), hex, ascii);
    }
    fflush(stdout);

    m_ubxBytesIn = 0;
    m_ubxBytesOut = 0;
    m_ubxBytesDropped = 0;
    m_rtcmBytesIn = 0;
    m_rtcmBytesOut = 0;
    m_ubxCmdBytesIn = 0;
    m_ubxCmdBytesOut = 0;
    m_ubxSampleLen = 0;
}