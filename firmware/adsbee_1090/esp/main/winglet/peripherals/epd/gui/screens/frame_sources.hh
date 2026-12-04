#ifndef FRAME_SOURCES_HH_
#define FRAME_SOURCES_HH_

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

// Pure conversions from the application's raw values to UiFrame fields (BUILD_SPEC §9, t-0478), kept free of ESP-IDF
// headers so they are unit tested on the host (gui/tools/test_frame_sources.cpp). Used by screen_manager.cpp.

namespace winglet_ui {

// Seconds since a message stamped at msg_ms (same 32-bit ms clock as now_ms); never negative (a message stamped just
// after now_ms is 0 s old).
inline double AgeSeconds(uint32_t now_ms, uint32_t msg_ms) {
    const int32_t d = static_cast<int32_t>(now_ms - msg_ms);
    return d > 0 ? d / 1000.0 : 0.0;
}

// UTC clock for the UI. The RP2040 forwards the GNSS UTC (whole seconds, 0 = unknown) once a second in its metrics;
// this anchors the ESP32's monotonic ms clock to it so the time runs smoothly between updates and keeps running if
// the GNSS time is lost later. Before the first UTC, TUnix() returns uptime seconds and Valid() is false (the clock
// shows "--:--"). It re-anchors only when the forwarded UTC disagrees by more than kReanchorMs, so the 1 s steps
// and jitter of the forwarded seconds never move the UI's time backwards (the model scrubs its history on a
// backward step of more than 1 s).
class UtcClock {
   public:
    static constexpr int64_t kReanchorMs = 2000;
    void Note(uint32_t gnss_utc_unix_s, uint32_t now_ms) {
        // Only a new value is a new reading: the same metrics are seen several times (every 200 ms), and a frozen
        // value (RP2040 stopped publishing) must not pull the clock back.
        if (gnss_utc_unix_s == 0 || gnss_utc_unix_s == last_seen_s_) return;
        last_seen_s_ = gnss_utc_unix_s;
        const int64_t offset_ms = static_cast<int64_t>(gnss_utc_unix_s) * 1000 - static_cast<int64_t>(now_ms);
        // The forwarded seconds are truncated (0..999 ms behind the true UTC): keep the anchor while the new value
        // agrees with it within that window plus the margin.
        if (!valid_ || offset_ms > offset_ms_ + kReanchorMs || offset_ms < offset_ms_ - kReanchorMs) {
            offset_ms_ = offset_ms + 500;  // middle of the truncation window
            valid_ = true;
        }
    }
    bool Valid() const { return valid_; }
    double TUnix(uint32_t now_ms) const {
        if (!valid_) return now_ms / 1000.0;
        return (static_cast<int64_t>(now_ms) + offset_ms_) / 1000.0;
    }

   private:
    bool valid_ = false;
    int64_t offset_ms_ = 0;
    uint32_t last_seen_s_ = 0;
};

// Device-level age of the last message (receivers LOST, "No data for n s"): the newest message time over the
// aircraft dictionary, remembered across pruning so the age keeps growing after the last aircraft is dropped.
// Null (NaN) until a message was ever heard (the receivers then show NONE, not LOST).
class LastMessageAge {
   public:
    void Note(uint32_t newest_msg_ms) {
        if (!have_ || static_cast<int32_t>(newest_msg_ms - last_ms_) > 0) {
            last_ms_ = newest_msg_ms;
            have_ = true;
        }
    }
    double AgeS(uint32_t now_ms) const { return have_ ? AgeSeconds(now_ms, last_ms_) : NAN; }

   private:
    bool have_ = false;
    uint32_t last_ms_ = 0;
};

// Short feed name for the UI from a feed URI ("feed.adsb.fi" -> "adsb.fi", "tcp://in.adsb.lol:30004/x" ->
// "adsb.lol", "192.168.1.20" kept): scheme, port and path removed, then the last two DNS labels. Empty in, empty out.
inline const char* FeedNameFromUri(const char* uri, char* out, size_t len) {
    if (len == 0) return out;
    out[0] = 0;
    if (!uri) return out;
    const char* s = std::strstr(uri, "://");
    s = s ? s + 3 : uri;
    size_t n = std::strcspn(s, ":/?");  // host part
    while (n && s[n - 1] == '.') n--;
    // an IP address (digits and dots only) is shown whole
    bool numeric = n > 0;
    for (size_t i = 0; i < n; i++)
        if (!(s[i] == '.' || (s[i] >= '0' && s[i] <= '9'))) numeric = false;
    size_t start = 0;
    if (!numeric) {
        int dots = 0;
        for (size_t i = n; i > 0; i--)
            if (s[i - 1] == '.' && ++dots == 2) { start = i; break; }
    }
    snprintf(out, len, "%.*s", (int)(n - start), s + start);
    return out;
}

}  // namespace winglet_ui

#endif  // FRAME_SOURCES_HH_
