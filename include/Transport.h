#pragma once

#include <stddef.h>
#include <stdint.h>

class Transport
{
public:
    Transport();
    ~Transport();

    bool begin();
    void update();

    size_t available() const;

    size_t read(uint8_t* buffer, size_t length);
    size_t write(const uint8_t* data, size_t length);       // RTCM UART, pin 4
    size_t writeUBX(const uint8_t* data, size_t length);     // UBX UART TX, pin 16

private:
    bool m_initialized;
};