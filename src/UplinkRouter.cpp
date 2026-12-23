#include "UplinkRouter.h"

#include <string.h>

namespace {
// Standard UBX 8-bit Fletcher checksum over class/id/length/payload, i.e.
// frame[2 .. len-2). `len` includes both sync bytes and the 2 checksum bytes.
bool ubxChecksumValid(const uint8_t* frame, size_t len) {
    if (len < 8) { // sync(2) + class/id(2) + length(2) + checksum(2), empty payload
        return false;
    }
    uint8_t ckA = 0, ckB = 0;
    for (size_t i = 2; i < len - 2; i++) {
        ckA = static_cast<uint8_t>(ckA + frame[i]);
        ckB = static_cast<uint8_t>(ckB + ckA);
    }
    return ckA == frame[len - 2] && ckB == frame[len - 1];
}
} // namespace

void UplinkRouter::feed(const uint8_t* data, size_t length, uint32_t nowMs) {
    if (data == nullptr || length == 0) {
        return;
    }
    m_lastInputMs = nowMs;
    for (size_t i = 0; i < length; i++) {
        route(data[i]);
        drainRescan();
    }
}

void UplinkRouter::poll(uint32_t nowMs) {
    if (m_state == State::IDLE) {
        return;
    }
    // Unsigned subtraction handles clock wraparound.
    if (static_cast<uint32_t>(nowMs - m_lastInputMs) < kStallReleaseMs) {
        return;
    }
    // Input has stopped, so whatever is pending can't be a command that's
    // still arriving. Release it - and anything its re-examination starts
    // holding, which has been waiting just as long - until nothing is held.
    // Each pass emits at least one byte, so this always terminates.
    while (m_state != State::IDLE) {
        rejectCandidate();
        drainRescan();
    }
}

void UplinkRouter::drainRescan() {
    // Anything a rejected candidate handed back is re-examined before the next
    // new byte. rejectCandidate() may refill m_rescan while this loop runs; it
    // always rewrites it from position 0, so re-reading the members each
    // iteration picks that up. Iterative, never recursive.
    while (m_rescanPos < m_rescanLen) {
        route(m_rescan[m_rescanPos++]);
    }
    m_rescanPos = 0;
    m_rescanLen = 0;
}

void UplinkRouter::route(uint8_t b) {
    switch (m_state) {
        case State::IDLE:
            if (b == 0xB5) {
                m_candidate[0] = b;
                m_candidateLen = 1;
                m_state = State::GOT_SYNC1;
            } else {
                m_sink.onRTCM(&b, 1);
            }
            break;

        case State::GOT_SYNC1:
            m_candidate[m_candidateLen++] = b;
            if (b == 0x62) {
                m_state = State::HEADER;
            } else {
                rejectCandidate(); // 0xB5 goes to RTCM; this byte is re-examined
            }
            break;

        case State::HEADER:
            m_candidate[m_candidateLen++] = b;
            if (m_candidateLen == 6) {
                const size_t payloadLen = static_cast<size_t>(m_candidate[4]) |
                                          (static_cast<size_t>(m_candidate[5]) << 8);
                const size_t totalLen = 6 + payloadLen + 2;
                if (totalLen > kCandidateMax) {
                    // Too big for any real command: almost certainly a chance
                    // sync match inside RTCM. Give up now rather than buffer
                    // (and delay) up to 64 KB of corrections.
                    rejectCandidate();
                } else {
                    m_payloadRemaining = totalLen - 6;
                    m_state = State::PAYLOAD;
                }
            }
            break;

        case State::PAYLOAD:
            m_candidate[m_candidateLen++] = b;
            if (--m_payloadRemaining == 0) {
                if (ubxChecksumValid(m_candidate, m_candidateLen)) {
                    acceptCandidate();
                } else {
                    rejectCandidate();
                }
            }
            break;
    }
}

void UplinkRouter::acceptCandidate() {
    m_sink.onUBX(m_candidate, m_candidateLen);
    m_candidateLen = 0;
    m_state = State::IDLE;
}

void UplinkRouter::rejectCandidate() {
    // Only the first byte (the 0xB5 that started it) is known to be RTCM. The
    // rest goes back for re-examination ahead of any bytes still waiting
    // there, preserving stream order: a genuine command may start inside it.
    //
    // Bound: a candidate built while m_rescan still had bytes took all of its
    // bytes from the front of m_rescan, so handing back all but one shrinks
    // m_rescan; one that outlived m_rescan is handed back alone. Either way
    // the result fits in kCandidateMax - 1 bytes.
    const uint8_t first = m_candidate[0];
    const size_t handBack = m_candidateLen - 1;
    const size_t waiting = m_rescanLen - m_rescanPos;

    m_candidateLen = 0;
    m_state = State::IDLE;
    m_sink.onRTCM(&first, 1);

    if (handBack + waiting > sizeof(m_rescan)) {
        // Can't happen given the bound above; if it ever did, deliver the
        // bytes as RTCM in order rather than drop or reorder anything.
        m_sink.onRTCM(m_candidate + 1, handBack);
        return;
    }
    memmove(m_rescan + handBack, m_rescan + m_rescanPos, waiting);
    memcpy(m_rescan, m_candidate + 1, handBack);
    m_rescanPos = 0;
    m_rescanLen = handBack + waiting;
}
