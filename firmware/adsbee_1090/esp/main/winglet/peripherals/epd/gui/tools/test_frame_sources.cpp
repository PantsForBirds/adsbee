// Host tests for the UiFrame source conversions (screens/frame_sources.hh, t-0478) and the clock they feed:
//   g++ -std=c++17 -Igui -Igui/screens gui/tools/test_frame_sources.cpp gui/ui_model.cpp -o /tmp/tfs && /tmp/tfs
//   (from firmware/adsbee_1090/esp/main/winglet/peripherals/epd)
#include <cmath>
#include <cstdio>
#include <cstring>

#include "frame_sources.hh"
#include "ui_model.hh"

using namespace winglet_ui;

static int failures = 0;
#define CHECK(cond)                                                       \
    do {                                                                  \
        if (!(cond)) {                                                    \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                                   \
        }                                                                 \
    } while (0)

static void TestAgeSeconds() {
    CHECK(AgeSeconds(5000, 2000) == 3.0);
    CHECK(AgeSeconds(2000, 2010) == 0.0);           // stamped just after now: fresh, never negative
    CHECK(AgeSeconds(500, 0xFFFFFE0Cu) == 1.0);     // across the 32-bit wrap (-500 ms -> +500 ms)
}

static void TestUtcClock() {
    char buf[8];
    UtcClock c;
    // before any GNSS time: uptime seconds, invalid (the clock shows --:--)
    CHECK(!c.Valid());
    CHECK(c.TUnix(12500) == 12.5);
    c.Note(0, 13000);  // 0 = unknown
    CHECK(!c.Valid());
    // 2026-11-29 18:44:40Z arrives at now 20000 ms
    const uint32_t t0 = 1795977880u;
    c.Note(t0, 20000);
    CHECK(c.Valid());
    CHECK(std::fabs(c.TUnix(20000) - (t0 + 0.5)) < 1e-6);
    CHECK(!std::strcmp(Clock(buf, sizeof buf, c.TUnix(20000)), "18:44"));
    // it runs on between updates and keeps running without them
    CHECK(std::fabs(c.TUnix(21000) - (t0 + 1.5)) < 1e-6);
    CHECK(!std::strcmp(Clock(buf, sizeof buf, c.TUnix(20000 + 20 * 1000)), "18:45"));
    // the same value seen again later (metrics read every 200 ms, or frozen): no change
    c.Note(t0, 23500);
    CHECK(std::fabs(c.TUnix(23500) - (t0 + 4.0)) < 1e-6);
    // the next seconds with up to ~1 s of jitter: the anchor holds, time never steps back
    double last = c.TUnix(24000);
    for (uint32_t k = 1; k <= 30; k++) {
        const uint32_t now = 24000 + k * 1000;
        c.Note(t0 + 4 + k, now - (k % 3) * 300);  // arrives 0, 300 or 600 ms late
        const double t = c.TUnix(now);
        CHECK(t >= last);
        CHECK(std::fabs(t - (t0 + 4 + k + 0.5)) < 1e-6);
        last = t;
    }
    // a real correction (> 2 s off) re-anchors
    c.Note(t0 + 100, 60000);
    CHECK(std::fabs(c.TUnix(60000) - (t0 + 100.5)) < 1e-6);
    // across midnight the clock wraps to 00:00
    UtcClock d;
    d.Note(1798761599u, 1000);  // 2026-12-31 23:59:59Z
    CHECK(!std::strcmp(Clock(buf, sizeof buf, d.TUnix(1000)), "23:59"));
    CHECK(!std::strcmp(Clock(buf, sizeof buf, d.TUnix(2000)), "00:00"));
}

static void TestLastMessageAge() {
    LastMessageAge a;
    CHECK(std::isnan(a.AgeS(1000)));  // nothing heard yet
    a.Note(1000);
    a.Note(4000);
    a.Note(2500);  // older aircraft do not pull it back
    CHECK(a.AgeS(4000) == 0.0);
    CHECK(a.AgeS(10000) == 6.0);
    // after pruning (no aircraft left, no more Note calls) the age keeps growing: receivers LOST after 60 s
    CHECK(a.AgeS(4000 + 61000) == 61.0);
    a.Note(70000);
    CHECK(a.AgeS(70500) == 0.5);
}

static void TestFeedNames() {
    char b[24];
    CHECK(!std::strcmp(FeedNameFromUri("feed.adsb.fi", b, sizeof b), "adsb.fi"));
    CHECK(!std::strcmp(FeedNameFromUri("in.adsb.lol", b, sizeof b), "adsb.lol"));
    CHECK(!std::strcmp(FeedNameFromUri("feed.airplanes.live", b, sizeof b), "airplanes.live"));
    CHECK(!std::strcmp(FeedNameFromUri("adsb.lol", b, sizeof b), "adsb.lol"));
    CHECK(!std::strcmp(FeedNameFromUri("tcp://feed.adsb.fi:30004/path", b, sizeof b), "adsb.fi"));
    CHECK(!std::strcmp(FeedNameFromUri("192.168.1.20", b, sizeof b), "192.168.1.20"));
    CHECK(!std::strcmp(FeedNameFromUri("localhost", b, sizeof b), "localhost"));
    CHECK(!std::strcmp(FeedNameFromUri("feed.adsb.fi.", b, sizeof b), "adsb.fi"));
    CHECK(!std::strcmp(FeedNameFromUri("", b, sizeof b), ""));
    CHECK(!std::strcmp(FeedNameFromUri(nullptr, b, sizeof b), ""));
    char small[6];
    CHECK(!std::strcmp(FeedNameFromUri("feed.airplanes.live", small, sizeof small), "airpl"));  // truncated, terminated
}

int main() {
    TestAgeSeconds();
    TestUtcClock();
    TestLastMessageAge();
    TestFeedNames();
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("test_frame_sources: all passed\n");
    return 0;
}
