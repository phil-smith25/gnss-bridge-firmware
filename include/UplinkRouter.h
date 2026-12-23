#pragma once

#include <stddef.h>
#include <stdint.h>

// Splits the single BLE uplink stream into RTCM corrections and UBX
// config/poll commands.
//
// The app sends both over one characteristic. RTCM3 payload bytes are
// unconstrained binary, so the UBX sync pair 0xB5 0x62 can turn up inside a
// correction message by coincidence. A candidate UBX frame is therefore only
// accepted once its length is plausible (<= kCandidateMax) AND its checksum
// matches. When a candidate is rejected, only its first byte is known to be
// RTCM: the rest is re-examined from the start, so a genuine command that
// began inside the rejected span is still found, and no byte is ever lost or
// reordered.
//
// A candidate is held only while it can still turn out to be a command. If
// input stops while one is pending (e.g. the base station pauses mid-stream),
// poll() releases it as RTCM once nothing has arrived for kStallReleaseMs, so
// corrections are never held back waiting for bytes that aren't coming. Real
// commands arrive whole in one BLE write, so they are never caught by this.
//
// Not thread-safe: the caller must serialize feed() and poll().
//
// Pure logic with no ESP-IDF dependencies, so it can be unit-tested on a
// desktop (see host_tests/).
class UplinkRouter {
public:
    // Receives the routed output, in stream order.
    class Sink {
    public:
        virtual ~Sink() = default;
        virtual void onRTCM(const uint8_t* data, size_t length) = 0;
        virtual void onUBX(const uint8_t* frame, size_t length) = 0;
    };

    // Largest UBX frame accepted as a command (sync + header + payload +
    // checksum). The app's biggest command is a 16-key VALSET (~200 bytes).
    static constexpr size_t kCandidateMax = 512;

    explicit UplinkRouter(Sink& sink) : m_sink(sink) {}

    // How long a pending candidate may wait for more input before poll()
    // releases it as RTCM.
    static constexpr uint32_t kStallReleaseMs = 200;

    // Feeds bytes as they arrive (any chunking: BLE writes can split a frame).
    // nowMs is a monotonic millisecond clock (wraparound is fine).
    void feed(const uint8_t* data, size_t length, uint32_t nowMs);

    // Call regularly (e.g. every loop pass). Releases a pending candidate as
    // RTCM if no input has arrived for kStallReleaseMs.
    void poll(uint32_t nowMs);

    // True while bytes are held waiting to see whether they form a command.
    bool hasPending() const { return m_state != State::IDLE; }

private:
    enum class State { IDLE, GOT_SYNC1, HEADER, PAYLOAD };

    void route(uint8_t b);
    void drainRescan();
    void acceptCandidate();
    void rejectCandidate();

    Sink& m_sink;
    State m_state = State::IDLE;
    uint32_t m_lastInputMs = 0;

    uint8_t m_candidate[kCandidateMax];
    size_t  m_candidateLen = 0;
    size_t  m_payloadRemaining = 0;

    // Bytes handed back by a rejected candidate, re-examined before any new
    // input. Never exceeds kCandidateMax - 1 bytes (see rejectCandidate()).
    uint8_t m_rescan[kCandidateMax];
    size_t  m_rescanPos = 0;
    size_t  m_rescanLen = 0;
};
