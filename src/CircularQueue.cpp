#include "CircularQueue.h"

// Ensure size_t is used consistently
CircularQueue::CircularQueue(size_t size)
{
    capacity = size;
    buffer = new uint8_t[capacity];
    head = 0;
    tail = 0;
    count = 0;
}

CircularQueue::~CircularQueue()
{
    delete[] buffer;
}

void CircularQueue::clear()
{
    portENTER_CRITICAL(&m_mux);
    head = 0;
    tail = 0;
    count = 0;
    portEXIT_CRITICAL(&m_mux);
}

bool CircularQueue::isEmpty() const
{
    portENTER_CRITICAL(&m_mux);
    bool result = (count == 0);
    portEXIT_CRITICAL(&m_mux);
    return result;
}

bool CircularQueue::isFull() const
{
    portENTER_CRITICAL(&m_mux);
    bool result = (count == capacity);
    portEXIT_CRITICAL(&m_mux);
    return result;
}

size_t CircularQueue::available() const
{
    portENTER_CRITICAL(&m_mux);
    size_t result = count;
    portEXIT_CRITICAL(&m_mux);
    return result;
}

size_t CircularQueue::freeSpace() const
{
    portENTER_CRITICAL(&m_mux);
    size_t result = capacity - count;
    portEXIT_CRITICAL(&m_mux);
    return result;
}

bool CircularQueue::push(uint8_t value)
{
    portENTER_CRITICAL(&m_mux);

    if (count == capacity)
    {
        portEXIT_CRITICAL(&m_mux);
        return false;
    }

    buffer[head] = value;
    head++;

    if (head >= capacity)
    {
        head = 0;
    }

    count++;
    portEXIT_CRITICAL(&m_mux);
    return true;
}

bool CircularQueue::pop(uint8_t &value)
{
    portENTER_CRITICAL(&m_mux);

    if (count == 0)
    {
        portEXIT_CRITICAL(&m_mux);
        return false;
    }

    value = buffer[tail];
    tail++;

    if (tail >= capacity)
    {
        tail = 0;
    }

    count--;
    portEXIT_CRITICAL(&m_mux);
    return true;
}

bool CircularQueue::peek(uint8_t &value) const
{
    portENTER_CRITICAL(&m_mux);

    if (count == 0)
    {
        portEXIT_CRITICAL(&m_mux);
        return false;
    }

    value = buffer[tail];
    portEXIT_CRITICAL(&m_mux);
    return true;
}

// Make sure parameter types are const uint8_t* and size_t
bool CircularQueue::pushBuffer(const uint8_t *data, size_t length)
{
    if (freeSpace() < length)
    {
        return false;
    }

    for (size_t i = 0; i < length; i++)
    {
        push(data[i]);
    }

    return true;
}

size_t CircularQueue::popBuffer(uint8_t *data, size_t length)
{
    size_t bytesRead = 0;

    while (bytesRead < length && !isEmpty())
    {
        pop(data[bytesRead]);
        bytesRead++;
    }

    return bytesRead;
}