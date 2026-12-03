#pragma once
// Synthetic key presses for AT+WINGLET_TEST=KEY / KEYS (t-0560), moved out of WingletApp (t-0589) so the host tests
// run the same code.
//
// The injector holds keys down in the raw expander bits, so they take the same debounce / event path as a finger.
// It lives in RAM only (a reboot or power cycle clears it), but it does NOT end with the console session: a KEYS run
// started over USB keeps pressing after the cable is pulled. t-0589: board 2 left the bench in the middle of a
// KEYS,200 run and kept pressing UP/DOWN in the owner's hand. So now:
//   - any real key contact disarms it (the hand on the keys wins; the held synthetic key is released at once);
//   - Disarm() for KEYS,STOP and EPD,DEFAULTS.
// Key bits: active-low in the raw byte; mask bits active-high: 0x01 BACK, 0x02 DOWN, 0x04 OK, 0x08 UP.
#include <cstdint>

namespace winglet_ui {

class KeyInjector {
   public:
    enum class Stop : uint8_t { kNone, kDone, kForbiddenScreen, kRealKey };

    // KEYS,<n>[,seed[,min gap[,max gap]]]: n random UP / DOWN presses from now_ms.
    void Start(uint32_t n, uint32_t seed, uint32_t gap_min_ms, uint32_t gap_max_ms, uint32_t now_ms) {
        left = n;
        done = 0;
        this->seed = seed;
        gap_min = gap_min_ms;
        gap_max = gap_max_ms > gap_min_ms ? gap_max_ms : gap_min_ms;
        next_ms = now_ms;
    }
    // KEY,<k>,<hold>: one key held for hold_ms. False if a key is held already.
    bool Hold(uint8_t m, uint32_t hold_ms, uint32_t now_ms) {
        if (!m || mask) return false;
        mask = m;
        until_ms = now_ms + hold_ms;
        return true;
    }
    // Stop everything: no further presses, the held key released.
    void Disarm() {
        left = 0;
        mask = 0;
    }
    bool armed() const { return left != 0 || mask != 0; }

    // Once per loop pass with the keys as read (real_bits, active-low; read_ok false = the read failed and real_bits
    // is the no-key default). Returns the raw bits with the synthetic key held; *stop says why a run ended this pass.
    uint8_t Apply(uint8_t real_bits, bool read_ok, uint32_t now_ms, bool forbidden_screen, Stop* stop) {
        *stop = Stop::kNone;
        const uint8_t real_down = read_ok ? (uint8_t)(~real_bits & 0x0F) : 0;
        if (real_down && armed()) {
            const bool run = left != 0;
            Disarm();
            if (run) *stop = Stop::kRealKey;
            return real_bits;
        }
        if (mask && static_cast<int32_t>(now_ms - until_ms) >= 0) mask = 0;
        if (!mask && left && static_cast<int32_t>(now_ms - next_ms) >= 0) {
            if (forbidden_screen) {
                left = 0;
                *stop = Stop::kForbiddenScreen;
            } else {
                seed = seed * 1664525u + 1013904223u;
                const uint32_t r = seed >> 8;
                mask = (r & 1) ? 0x08 : 0x02;          // UP : DOWN
                until_ms = now_ms + 60 + (r >> 1) % 141;  // hold 60..200 ms
                const uint32_t span = gap_max - gap_min;
                next_ms = until_ms + gap_min + (span ? (r >> 9) % (span + 1) : 0);
                left--;
                done++;
                if (!left) *stop = Stop::kDone;
            }
        }
        return (uint8_t)(real_bits & ~mask);
    }

    uint8_t mask = 0;       // synthetic keys held down now (active-high)
    uint32_t until_ms = 0;  // release time of the held key
    uint32_t left = 0;      // KEYS: presses still to do
    uint32_t next_ms = 0;   // KEYS: next press
    uint32_t seed = 1;
    uint32_t gap_min = 400, gap_max = 3000;
    uint32_t done = 0;
};

}  // namespace winglet_ui
