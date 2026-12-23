#pragma once

#include <stdint.h>
#include <atomic>

#include "RoleConfig.h"

extern "C" {
#include "esp_event.h"
}

// =====================================================
// Base-station role
// =====================================================
// Reads the base F9P's RTCM3 output from its UART (same pins as the rover's
// UBX port: F9P TX -> pin 17, pin 16 -> F9P RX) and uploads it to an NTRIP
// caster over Wi-Fi as an NTRIP v1 SOURCE - the ESP-IDF port of the old
// Arduino sketch Arduino/Base_sketch_good. Settings come from RoleConfig
// (the `bridgecfg` partition), never from the source.
//
// Caster etiquette (rtk2go bans IPs that hammer it): every connection
// attempt, successful or not, is spaced at least CASTER_RETRY_MS apart.
class BaseStation {
public:
    explicit BaseStation(const RoleConfig& config);

    bool begin();
    void update(); // call in a loop from the base task; blocks up to ~10 ms

private:
    const RoleConfig& m_config;

    int m_socket;
    int64_t m_lastCasterAttemptUs; // 0 = never tried
    int64_t m_lastWifiAttemptUs;
    int64_t m_lastSocketCheckUs;
    int64_t m_lastStatsUs;

    std::atomic<bool> m_wifiUp;      // has an IP address
    std::atomic<bool> m_wifiStarted;

    uint32_t m_bytesIn;      // F9P -> ESP32, this stats cycle
    uint32_t m_bytesOut;     // ESP32 -> caster, this stats cycle
    uint32_t m_bytesDropped; // read while the caster wasn't connected, or a send failed
    uint64_t m_totalOut;

    // Connection history, shown on every [Stats] line so one glance at the
    // monitor explains an unstable mountpoint (the per-event messages scroll
    // away, and are lost entirely when nobody is watching).
    uint32_t m_casterDrops;          // streaming connections that ended
    uint32_t m_casterFailures;       // attempts that never got to streaming
    int64_t  m_streamingSinceUs;     // 0 = not streaming
    std::atomic<uint32_t> m_wifiDrops;
    std::atomic<int> m_lastWifiReason;
    char m_lastProblem[96];
    void noteProblem(const char* format, ...);

    uint8_t m_buffer[1024];

    // RTCM waiting to go to the caster. The receiver emits one burst per
    // epoch; it's sent as one block when the UART goes quiet (burst over),
    // instead of as ~100 tiny TCP segments a second - those overflowed lwip's
    // send queue whenever the path to the caster slowed, so sends blocked and
    // the connection was dropped (v1.2.1 field logs).
    uint8_t m_pending[4096];
    size_t  m_pendingLength;
    int64_t m_pendingSinceUs;
    void queueForCaster(const uint8_t* data, size_t length);
    void flushToCaster();

    bool beginUart();
    bool beginWifi();
    void connectCaster();
    void closeCaster(const char* reason);
    bool sendAll(const uint8_t* data, size_t length);
    void checkCasterSocket();
    void printStats();

    static void onWifiEvent(void* arg, esp_event_base_t base, int32_t id, void* data);
};
