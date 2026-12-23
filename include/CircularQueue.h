#pragma once

#include <stdint.h>
#include <stddef.h>

extern "C" {
#include "freertos/FreeRTOS.h"
}

class CircularQueue
{
public:

    explicit CircularQueue(size_t size);
    ~CircularQueue();

    bool push(uint8_t value);
    bool pop(uint8_t &value);
    bool peek(uint8_t &value) const;
    
    bool pushBuffer(const uint8_t *data, size_t length);
    size_t popBuffer(uint8_t *data, size_t length);

    void clear();

    bool isEmpty() const;
    bool isFull() const;

    size_t available() const;
    size_t freeSpace() const;

private:

    uint8_t *buffer;

    size_t capacity;

    size_t head;
    size_t tail;
    size_t count;

    // Guards head/tail/count/buffer. RTCM data crosses from the NimBLE host
    // task (pushBuffer, on write) to the bridge task (popBuffer, on drain),
    // so this is a real cross-task producer/consumer, not same-task reentrancy.
    mutable portMUX_TYPE m_mux = portMUX_INITIALIZER_UNLOCKED;
};