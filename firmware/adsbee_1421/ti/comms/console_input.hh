#pragma once

#include <stdint.h>

#include "console_autobaud.hh"

// Limits on the console input handled in one main loop pass, so that a host sending without pause can't keep the loop
// and its watchdog feed from running. Pure logic, shared with the host tests.
namespace ConsoleInput {

// Most NULs skipped in one read. A byte takes about 40 us, so a stream of NULs ends the pass after 2.5 ms.
static constexpr uint16_t kMaxIgnoredBytesPerRead = 64;

// Longest time one pass keeps taking input. The 512 B receive ring overflows if the rest of the loop takes longer than
// it lasts (22 ms at 230400 baud; a report of many aircraft takes 50 ms), so a host sending commands without pause
// loses some at each end of a pass. The last command can block for another 2.4 s (AT+BAUD_RATE at 9600 baud), which
// must still end within the shortest watchdog timeout, 5 s.
static constexpr uint32_t kMaxPassMs = 1000;

/**
 * Reads the next byte that isn't ignored.
 * @param[in] read Callable bool(char&) that reads one byte. Returns false if none is waiting.
 * @param[out] c The byte.
 * @retval False if no byte is waiting, or after kMaxIgnoredBytesPerRead ignored ones (more may be waiting then).
 */
template <typename Read>
bool NextByte(Read read, char& c) {
    for (uint16_t i = 0; i < kMaxIgnoredBytesPerRead; i++) {
        if (!read(c)) return false;
        if (!ConsoleAutobaud::IgnoredConsoleByte(c)) return true;
    }
    return false;
}

// Ends a pass that has taken input for kMaxPassMs.
class PassLimit {
   public:
    explicit PassLimit(uint32_t start_ms) : start_ms_(start_ms) {}

    /**
     * Call after each byte. Looks at the clock only after a line, which may have run a command, and every 64 bytes,
     * because reading the clock for each byte would slow the input down.
     * @param[in] c The byte.
     * @param[in] now_ms Callable uint32_t() that returns the time in milliseconds.
     * @retval True if the pass should take no more input.
     */
    template <typename NowMs>
    bool Reached(char c, NowMs now_ms) {
        num_bytes_++;
        if (c != '\n' && num_bytes_ % 64 != 0) return false;
        return now_ms() - start_ms_ >= kMaxPassMs;
    }

   private:
    uint32_t start_ms_;
    uint16_t num_bytes_ = 0;
};

}  // namespace ConsoleInput
