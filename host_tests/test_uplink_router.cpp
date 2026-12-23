// Desktop unit tests for UplinkRouter (no ESP32 needed).
//
//   c++ -std=c++17 -O1 -Wall -Wextra -I include src/UplinkRouter.cpp \
//       host_tests/test_uplink_router.cpp -o /tmp/test_uplink_router && /tmp/test_uplink_router
//
// Each test builds an uplink stream from known RTCM bytes and known genuine
// UBX commands, feeds it to the router in arbitrary chunks (like BLE writes),
// and checks that the RTCM output is exactly the RTCM input (nothing lost,
// nothing added, nothing reordered) and the UBX output is exactly the genuine
// commands, in order. It also runs the previous router logic on the same
// streams to show the bug this version fixes.

#include "UplinkRouter.h"

#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using Bytes = std::vector<uint8_t>;

struct Recorder : UplinkRouter::Sink {
    Bytes rtcm;
    std::vector<Bytes> ubx;
    void onRTCM(const uint8_t* d, size_t n) override { rtcm.insert(rtcm.end(), d, d + n); }
    void onUBX(const uint8_t* d, size_t n) override { ubx.emplace_back(d, d + n); }
};

static Bytes ubxFrame(uint8_t cls, uint8_t id, const Bytes& payload) {
    Bytes f = {0xB5, 0x62, cls, id, static_cast<uint8_t>(payload.size() & 0xFF),
               static_cast<uint8_t>(payload.size() >> 8)};
    f.insert(f.end(), payload.begin(), payload.end());
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < f.size(); i++) { a += f[i]; b += a; }
    f.push_back(a);
    f.push_back(b);
    return f;
}

// One stream under construction: what goes on the wire, and what should come out.
struct Stream {
    Bytes wire, expectRTCM;
    std::vector<Bytes> expectUBX;
    void rtcm(const Bytes& b) { wire.insert(wire.end(), b.begin(), b.end()); expectRTCM.insert(expectRTCM.end(), b.begin(), b.end()); }
    void ubx(const Bytes& f) { wire.insert(wire.end(), f.begin(), f.end()); expectUBX.push_back(f); }
};

// Feeds `wire` in random-sized chunks (1..244 bytes, like BLE writes).
template <typename Router>
static void feedChunked(Router& r, const Bytes& wire, std::mt19937& rng) {
    size_t i = 0;
    while (i < wire.size()) {
        size_t n = std::min<size_t>(wire.size() - i, 1 + rng() % 244);
        r.feed(wire.data() + i, n);
        i += n;
    }
}

// --- The previous router (commit 9469155), for comparison -------------------
struct OldRouter {
    Recorder& out;
    enum class S { IDLE, SYNC1, HEADER, PAYLOAD } s = S::IDLE;
    uint8_t cand[512]; size_t len = 0, remaining = 0;
    explicit OldRouter(Recorder& o) : out(o) {}
    void feed(const uint8_t* d, size_t n) { for (size_t i = 0; i < n; i++) route(d[i]); }
    void route(uint8_t b) {
        switch (s) {
            case S::IDLE: if (b == 0xB5) { cand[0] = b; len = 1; s = S::SYNC1; } else out.onRTCM(&b, 1); break;
            case S::SYNC1:
                if (b == 0x62) { cand[1] = b; len = 2; s = S::HEADER; }
                else { out.onRTCM(cand, 1); len = 0; s = S::IDLE; route(b); }
                break;
            case S::HEADER:
                cand[len++] = b;
                if (len == 6) {
                    size_t total = 8 + (cand[4] | (cand[5] << 8));
                    if (total > 512) { out.onRTCM(cand, len); len = 0; s = S::IDLE; }
                    else { remaining = total - 6; s = S::PAYLOAD; }
                }
                break;
            case S::PAYLOAD:
                cand[len++] = b;
                if (--remaining == 0) {
                    uint8_t a = 0, c = 0;
                    for (size_t i = 2; i < len - 2; i++) { a += cand[i]; c += a; }
                    if (a == cand[len - 2] && c == cand[len - 1]) out.onUBX(cand, len); else out.onRTCM(cand, len);
                    len = 0; s = S::IDLE;
                }
                break;
        }
    }
};

static int failures = 0;

static bool check(const char* name, const Stream& st, const Recorder& got, bool quiet = false) {
    bool ok = got.rtcm == st.expectRTCM && got.ubx == st.expectUBX;
    if (!ok && !quiet) {
        std::printf("  FAIL %s: rtcm %zu/%zu bytes%s, ubx %zu/%zu frames\n", name, got.rtcm.size(),
                    st.expectRTCM.size(), got.rtcm == st.expectRTCM ? "" : " (MISMATCH)", got.ubx.size(),
                    st.expectUBX.size());
    }
    return ok;
}

// The router under test, with a simulated clock (1 ms per BLE write unless a
// test advances it further).
struct ClockedRouter {
    UplinkRouter r;
    uint32_t now = 1000;
    explicit ClockedRouter(Recorder& rec) : r(rec) {}
    void feed(const uint8_t* d, size_t n) { r.feed(d, n, now); now += 1; r.poll(now); }
    void pause(uint32_t ms) { now += ms; r.poll(now); }
};

static bool runNew(const char* name, const Stream& st, std::mt19937& rng, bool quiet = false) {
    Recorder rec;
    ClockedRouter router(rec);
    feedChunked(router, st.wire, rng);
    bool ok = check(name, st, rec, quiet);
    if (!ok) failures++;
    return ok;
}

static bool runOld(const Stream& st, std::mt19937& rng) {
    Recorder rec;
    OldRouter router(rec);
    feedChunked(router, st.wire, rng);
    return check("old", st, rec, true);
}

// Random RTCM-like bytes with no 0xB5, so the only sync matches are the ones a
// test plants deliberately (keeps every expected outcome exact).
static Bytes rtcmBytes(std::mt19937& rng, size_t n) {
    Bytes b(n);
    for (auto& x : b) { do { x = rng() & 0xFF; } while (x == 0xB5); }
    return b;
}

// A false sync: B5 62 + class/id + a length, with no valid frame following.
static Bytes falseSync(uint16_t claimedLen) {
    return {0xB5, 0x62, 0x01, 0x07, static_cast<uint8_t>(claimedLen & 0xFF), static_cast<uint8_t>(claimedLen >> 8)};
}

int main() {
    std::mt19937 rng(20261215);
    const Bytes monVer = ubxFrame(0x0A, 0x04, {});
    const Bytes valget = ubxFrame(0x06, 0x8B, {0, 0, 0, 0, 0xA4, 0x00, 0x11, 0x20});
    Bytes big(4 + 16 * 12, 0x11);
    const Bytes valset16 = ubxFrame(0x06, 0x8A, big); // ~204-byte frame, the app's largest

    std::printf("Directed tests\n");
    {
        Stream st; st.rtcm(rtcmBytes(rng, 5000));
        std::printf("  %s pure RTCM\n", runNew("pure RTCM", st, rng) ? "ok  " : "FAIL");
    }
    {
        Stream st; st.ubx(monVer); st.ubx(valget); st.ubx(valset16);
        std::printf("  %s genuine commands only\n", runNew("commands only", st, rng) ? "ok  " : "FAIL");
    }
    {
        Stream st; st.rtcm(rtcmBytes(rng, 300)); st.ubx(valget); st.rtcm(rtcmBytes(rng, 300)); st.ubx(valset16); st.rtcm(rtcmBytes(rng, 50));
        std::printf("  %s commands between RTCM\n", runNew("commands between RTCM", st, rng) ? "ok  " : "FAIL");
    }
    {
        Stream st; Bytes fs = falseSync(20); st.rtcm(rtcmBytes(rng, 100)); st.rtcm(fs); st.rtcm(rtcmBytes(rng, 200));
        std::printf("  %s false sync, bad checksum -> all RTCM\n", runNew("false sync", st, rng) ? "ok  " : "FAIL");
    }
    {
        Stream st; st.rtcm(rtcmBytes(rng, 100)); st.rtcm(falseSync(60000)); st.rtcm(rtcmBytes(rng, 200));
        std::printf("  %s false sync with huge length -> rejected at once\n", runNew("huge length", st, rng) ? "ok  " : "FAIL");
    }
    {
        Stream st; st.rtcm({0xB5}); st.ubx(monVer); st.rtcm(rtcmBytes(rng, 20));
        std::printf("  %s lone 0xB5 right before a command\n", runNew("lone B5", st, rng) ? "ok  " : "FAIL");
    }
    {
        // THE fix #2 case: a false sync claims 100 bytes, and a genuine command
        // starts 10 bytes later - inside the span the false candidate grabs.
        Stream st; st.rtcm(rtcmBytes(rng, 50)); st.rtcm(falseSync(100)); st.rtcm(rtcmBytes(rng, 10));
        st.ubx(valget); st.rtcm(rtcmBytes(rng, 300));
        bool okNew = runNew("command inside false candidate", st, rng);
        bool okOld = runOld(st, rng);
        std::printf("  %s command inside a false candidate  (old router: %s)\n", okNew ? "ok  " : "FAIL",
                    okOld ? "ok" : "LOSES the command");
    }
    {
        // Nested: false sync, inside it another false sync, inside that a real command.
        Stream st; st.rtcm(falseSync(200)); st.rtcm(rtcmBytes(rng, 5)); st.rtcm(falseSync(80));
        st.rtcm(rtcmBytes(rng, 7)); st.ubx(monVer); st.rtcm(rtcmBytes(rng, 400));
        std::printf("  %s nested false syncs around a command\n", runNew("nested", st, rng) ? "ok  " : "FAIL");
    }

    const Bytes commands[] = {monVer, valget, valset16};

    std::printf("Stall release (fix #3)\n");
    {
        // A false sync arrives, then input stops: its bytes must not be held.
        Bytes before = rtcmBytes(rng, 40), fs = falseSync(100), after = rtcmBytes(rng, 15);
        Recorder rec; ClockedRouter router(rec);
        router.feed(before.data(), before.size());
        router.feed(fs.data(), fs.size());
        router.feed(after.data(), after.size());
        Bytes sent = before; sent.insert(sent.end(), fs.begin(), fs.end()); sent.insert(sent.end(), after.begin(), after.end());
        bool heldEarly = router.r.hasPending() && rec.rtcm.size() == before.size();
        router.pause(100);
        bool stillHeld = router.r.hasPending() && rec.rtcm.size() == before.size();
        router.pause(150); // now 250+ ms since the last input
        bool released = !router.r.hasPending() && rec.rtcm == sent && rec.ubx.empty();
        // Normal routing afterwards: RTCM, then a genuine command, still recognized.
        Bytes more = rtcmBytes(rng, 30);
        router.feed(more.data(), more.size());
        router.feed(valget.data(), valget.size());
        sent.insert(sent.end(), more.begin(), more.end());
        bool after_ok = rec.rtcm == sent && rec.ubx.size() == 1 && rec.ubx[0] == valget;
        bool ok = heldEarly && stillHeld && released && after_ok;
        if (!ok) failures++;
        std::printf("  %s held at 0 ms and 100 ms, released at 250 ms, routing normal after\n", ok ? "ok  " : "FAIL");
    }
    {
        // A lone 0xB5 at the end of a burst, then silence.
        Bytes burst = rtcmBytes(rng, 25); burst.push_back(0xB5);
        Recorder rec; ClockedRouter router(rec);
        router.feed(burst.data(), burst.size());
        router.pause(300);
        bool ok = !router.r.hasPending() && rec.rtcm == burst;
        if (!ok) failures++;
        std::printf("  %s lone trailing 0xB5 released after a pause\n", ok ? "ok  " : "FAIL");
    }
    {
        // A complete genuine command never waits on the timer.
        Recorder rec; ClockedRouter router(rec);
        router.feed(valset16.data(), valset16.size());
        bool ok = !router.r.hasPending() && rec.ubx.size() == 1 && rec.ubx[0] == valset16 && rec.rtcm.empty();
        if (!ok) failures++;
        std::printf("  %s complete command delivered immediately, nothing held\n", ok ? "ok  " : "FAIL");
    }
    {
        // Clock wraparound: last input just before uint32 wraps, poll just after.
        Bytes fs = falseSync(100);
        Recorder rec; UplinkRouter r(rec);
        r.feed(fs.data(), fs.size(), 0xFFFFFF00u);
        r.poll(0x00000010u); // 0x110 = 272 ms later, across the wrap
        bool ok = !r.hasPending() && rec.rtcm == fs;
        if (!ok) failures++;
        std::printf("  %s release works across clock wraparound\n", ok ? "ok  " : "FAIL");
    }

    std::printf("Randomized streams with pauses (20000)\n");
    for (int iter = 0; iter < 20000; iter++) {
        Stream st;
        Recorder rec; ClockedRouter router(rec);
        int pieces = 1 + rng() % 12;
        for (int p = 0; p < pieces; p++) {
            Stream piece;
            switch (rng() % 5) {
                case 0: piece.ubx(commands[rng() % 3]); break;
                case 1: piece.rtcm(falseSync(static_cast<uint16_t>(rng() % 600))); break;
                case 2: piece.rtcm({0xB5}); break;
                default: piece.rtcm(rtcmBytes(rng, rng() % 400)); break;
            }
            feedChunked(router, piece.wire, rng);
            st.wire.insert(st.wire.end(), piece.wire.begin(), piece.wire.end());
            st.expectRTCM.insert(st.expectRTCM.end(), piece.expectRTCM.begin(), piece.expectRTCM.end());
            st.expectUBX.insert(st.expectUBX.end(), piece.expectUBX.begin(), piece.expectUBX.end());
            if (rng() % 3 == 0) router.pause(200 + rng() % 500); // stream pauses between pieces
        }
        router.pause(1000); // let anything still held go
        if (!check("random+pauses", st, rec, iter > 20)) {
            failures++;
            if (failures > 20) break;
        }
    }
    std::printf("  %s\n", failures == 0 ? "all exact" : "FAILURES");

    std::printf("Randomized streams (20000, random chunking)\n");
    int oldLost = 0;
    for (int iter = 0; iter < 20000; iter++) {
        Stream st;
        int pieces = 1 + rng() % 12;
        for (int p = 0; p < pieces; p++) {
            switch (rng() % 5) {
                case 0: st.ubx(commands[rng() % 3]); break;
                case 1: st.rtcm(falseSync(static_cast<uint16_t>(rng() % 600))); break;   // plausible or too big
                case 2: st.rtcm({0xB5}); break;                                          // lone B5
                default: st.rtcm(rtcmBytes(rng, rng() % 400)); break;
            }
        }
        st.rtcm(rtcmBytes(rng, 700)); // enough trailing RTCM for any open candidate to resolve
        if (!runNew("random", st, rng, iter > 20)) {
            if (failures > 20) break;
        }
        if (!runOld(st, rng)) oldLost++;
    }
    std::printf("  new router: %s\n", failures == 0 ? "all exact" : "FAILURES");
    std::printf("  old router: wrong output in %d of 20000 streams\n", oldLost);

    std::printf("\n%s\n", failures == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
    return failures == 0 ? 0 : 1;
}
