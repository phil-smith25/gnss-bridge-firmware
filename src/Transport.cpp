#include "Transport.h"
#include "BridgeConfig.h"

#include <driver/uart.h>
#include <string.h>
#include <stdio.h>

Transport::Transport()
    : m_initialized(false)
{
}

Transport::~Transport()
{
    if (m_initialized)
    {
        uart_driver_delete(UBX_UART);
        uart_driver_delete(RTCM_UART);
    }
}

bool Transport::begin()
{
    printf("[Transport] begin()\r\n");
    fflush(stdout);

    // ==============================
    // UBX UART - F9P TX -> ESP32 RX (pin 17, streaming),
    //            ESP32 TX -> F9P RX (pin 16, config/poll commands)
    // ==============================

    printf("[Transport] Configuring UBX UART...\r\n");
    fflush(stdout);
    uart_config_t ubx_config{};
    ubx_config.baud_rate = UBX_BAUD;
    ubx_config.data_bits = UART_DATA_8_BITS;
    ubx_config.parity = UART_PARITY_DISABLE;
    ubx_config.stop_bits = UART_STOP_BITS_1;
    ubx_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    ubx_config.rx_flow_ctrl_thresh = 0;
    ubx_config.source_clk = UART_SCLK_DEFAULT;

    if (uart_param_config(UBX_UART, &ubx_config) != ESP_OK)
    {
        printf("[Transport] ERROR: uart_param_config(UBX) failed\r\n");
        fflush(stdout);
        return false;
    }

    printf("[Transport] Setting UBX pins...\r\n");
    fflush(stdout);
    
    if (uart_set_pin(
            UBX_UART,
            UBX_TX_PIN,
            UBX_RX_PIN,
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE) != ESP_OK)
    {
        printf("[Transport] ERROR: uart_set_pin(UBX) failed\r\n");
        fflush(stdout);
        return false;
    }

    printf("[Transport] Installing UBX driver...\r\n");
    fflush(stdout);
    if (uart_driver_install(
            UBX_UART,
            UBX_UART_BUFFER_SIZE,
            UBX_UART_TX_BUFFER_SIZE,
            0,
            nullptr,
            0) != ESP_OK)
    {
        printf("[Transport] ERROR: uart_driver_install(UBX) failed\r\n");
        fflush(stdout);
        return false;
    }

    // ==============================
    // RTCM UART - ESP32 TX -> F9P RX
    // ==============================

    printf("[Transport] Configuring RTCM UART...\r\n");
    fflush(stdout);
    uart_config_t rtcm_config{};
    rtcm_config.baud_rate = RTCM_BAUD;
    rtcm_config.data_bits = UART_DATA_8_BITS;
    rtcm_config.parity = UART_PARITY_DISABLE;
    rtcm_config.stop_bits = UART_STOP_BITS_1;
    rtcm_config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    rtcm_config.rx_flow_ctrl_thresh = 0;
    rtcm_config.source_clk = UART_SCLK_DEFAULT;

    if (uart_param_config(RTCM_UART, &rtcm_config) != ESP_OK)
    {
        printf("[Transport] ERROR: uart_param_config(RTCM) failed\r\n");
        fflush(stdout);
        return false;
    }

    printf("[Transport] Setting RTCM pins...\r\n");
    fflush(stdout);
    
    if (uart_set_pin(
            RTCM_UART,
            RTCM_TX_PIN,        
            UART_PIN_NO_CHANGE, 
            UART_PIN_NO_CHANGE,
            UART_PIN_NO_CHANGE) != ESP_OK)
    {
        printf("[Transport] ERROR: uart_set_pin(RTCM) failed\r\n");
        fflush(stdout);
        return false;
    }

    printf("[Transport] Installing RTCM driver...\r\n");
    fflush(stdout);
    if (uart_driver_install(
            RTCM_UART,
            256,
            2048,
            0,
            nullptr,
            0) != ESP_OK)
    {
        printf("[Transport] ERROR: uart_driver_install(RTCM) failed\r\n");
        fflush(stdout);
        return false;
    }

    printf("[Transport] Ready\r\n");
    fflush(stdout);
    m_initialized = true;
    return true;
}

void Transport::update()
{
    // Non-blocking maintenance
}

size_t Transport::available() const
{
    if (!m_initialized)
        return 0;

    size_t bytes = 0;
    uart_get_buffered_data_len(UBX_UART, &bytes);
    return bytes;
}

size_t Transport::read(uint8_t* buffer, size_t length)
{
    if (!m_initialized || buffer == nullptr || length == 0)
        return 0;

    int count = uart_read_bytes(UBX_UART, buffer, length, 0);
    return (count > 0) ? count : 0;
}

size_t Transport::write(const uint8_t* data, size_t length)
{
    if (!m_initialized || data == nullptr || length == 0)
        return 0;

    int count = uart_write_bytes(RTCM_UART, data, length);
    return (count > 0) ? count : 0;
}

size_t Transport::writeUBX(const uint8_t* data, size_t length)
{
    if (!m_initialized || data == nullptr || length == 0)
        return 0;

    int count = uart_write_bytes(UBX_UART, data, length);
    return (count > 0) ? count : 0;
}