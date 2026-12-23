#pragma once

#include <stdint.h>

#include "Transport.h"
#include "CircularQueue.h"
#include "BLEBridge.h"
#include "UplinkRouter.h"

extern "C" {
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
}

class Bridge : private UplinkRouter::Sink {
public:
    Bridge();
    ~Bridge();

    bool begin();
    void update();

    // Callback execution when BLEClient writes to rxCharacteristic. Content
    // is routed per-byte: UBX-framed data (config/poll commands) goes to
    // the UBX UART TX (pin 16); everything else is treated as RTCM.
    void handleUplinkWrite(const uint8_t* data, size_t length);

private:
    Transport m_transport;
    BLEBridge m_bleBridge;

    CircularQueue m_ubxQueue;
    CircularQueue m_rtcmQueue;
    CircularQueue m_ubxCmdQueue; // BLE -> F9P config/poll commands (pin 16)

    // Throughput counters, reset every print cycle by printStats()
    uint32_t m_ubxBytesIn;     // F9P -> ESP32 (UBX/PVT UART RX, pin 17 @460800)
    uint32_t m_ubxBytesOut;    // ESP32 -> BLE (Rover TX notify)
    uint32_t m_ubxBytesDropped; // lost on the way: queue full, or BLE stack refused the notify
    uint32_t m_rtcmBytesIn;    // BLE -> ESP32 (Rover RX write, RTCM share)
    uint32_t m_rtcmBytesOut;   // ESP32 -> F9P (RTCM UART TX, pin 4 @115200)
    uint32_t m_ubxCmdBytesIn;  // BLE -> ESP32 (Rover RX write, UBX cmd share)
    uint32_t m_ubxCmdBytesOut; // ESP32 -> F9P (UBX UART TX, pin 16 @460800)
    int64_t  m_lastStatsUs;

    // One-shot-per-cycle raw sample of what the F9P is actually sending,
    // so we can tell UBX binary apart from NMEA/other output at a glance.
    // UART read buffer for the F9P/X20 UBX stream (see update()).
    uint8_t m_uartRxBuffer[1024];

    uint8_t m_ubxSample[16];
    size_t  m_ubxSampleLen;

    // Splits the single BLE uplink into RTCM and UBX commands; a candidate UBX
    // frame is only accepted if its length is plausible and its checksum
    // matches, and a rejected one is re-examined so nothing is lost. See
    // UplinkRouter.h (unit-tested on a desktop in host_tests/).
    UplinkRouter m_uplinkRouter;
    // The router is fed from the NimBLE host task (handleUplinkWrite) and
    // polled from the bridge task (update), so access is serialized.
    SemaphoreHandle_t m_uplinkMutex;
    void onRTCM(const uint8_t* data, size_t length) override;
    void onUBX(const uint8_t* frame, size_t length) override;

    void printStats();
};