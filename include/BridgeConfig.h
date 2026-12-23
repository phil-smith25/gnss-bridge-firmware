#pragma once

#include <stddef.h>
#include <driver/uart.h>

// =====================================================
// Firmware Identity
// =====================================================
// Bump FIRMWARE_VERSION on any meaningful change to firmware behavior.
// The role (rover or base) is not compiled in: it's read at boot from the
// `bridgecfg` partition - see RoleConfig.h.

constexpr const char* FIRMWARE_VERSION = "1.2.1";

// =====================================================
// Queue Configuration
// =====================================================

constexpr size_t UBX_QUEUE_SIZE     = 8192;
constexpr size_t RTCM_QUEUE_SIZE    = 8192;
constexpr size_t UBX_CMD_QUEUE_SIZE = 1024; // config/poll commands are tiny; generous headroom

// =====================================================
// UBX UART (F9P <-> ESP32)
// =====================================================
// Bidirectional: F9P streams UBX/PVT out on its UART1 TX (-> ESP32 RX,
// pin 17) and the ESP32 can send config/poll commands back on the same
// port's RX (-> ESP32 TX, pin 16). Responses (ACK-ACK/NAK, poll replies)
// come back interleaved in the same pin-17 stream already being read.

constexpr uart_port_t UBX_UART = UART_NUM_0;

constexpr int UBX_RX_PIN = 17;
constexpr int UBX_TX_PIN = 16;
constexpr int UBX_BAUD   = 460800;

// =====================================================
// RTCM UART (ESP32 -> F9P)
// =====================================================

constexpr uart_port_t RTCM_UART = UART_NUM_1;

constexpr int RTCM_RX_PIN = UART_PIN_NO_CHANGE;
constexpr int RTCM_TX_PIN = 4;
constexpr int RTCM_BAUD   = 115200;

// =====================================================
// UART Driver Configuration
// =====================================================

constexpr int UBX_UART_BUFFER_SIZE    = 4096;
constexpr int UBX_UART_TX_BUFFER_SIZE = 1024; // config/poll commands only; small and infrequent
constexpr int RTCM_UART_BUFFER_SIZE   = 4096;

// =====================================================
// FreeRTOS Configuration
// =====================================================

constexpr int BRIDGE_TASK_PRIORITY = 5;
constexpr int BRIDGE_TASK_STACK    = 4096;
constexpr int BASE_TASK_STACK      = 6144; // DNS + lwip sockets need more than the rover