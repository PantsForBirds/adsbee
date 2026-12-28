// FormatText() (common/utils/text_format.hh) writes and returns what snprintf() does.
#include <climits>
#include <cmath>
#include <cstring>
#include <random>
#include <string>

#include "gtest/gtest.h"
#include "text_format.hh"

namespace {

template <typename... Args>
void ExpectSame(size_t buf_len, const char* format, Args... args) {
    char ours[128], theirs[128];
    memset(ours, '#', sizeof(ours));
    memset(theirs, '#', sizeof(theirs));
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wformat-security"
#pragma GCC diagnostic ignored "-Wformat-truncation"
    const int our_len = FormatText(ours, buf_len, format, args...);
    const int their_len = snprintf(theirs, buf_len, format, args...);
#pragma GCC diagnostic pop
    ASSERT_EQ(our_len, their_len) << format;
    ASSERT_EQ(memcmp(ours, theirs, sizeof(ours)), 0) << format << ": " << ours << " instead of " << theirs;
}

TEST(TextFormat, Integers) {
    std::mt19937 rng(1);
    for (int i = 0; i < 200000; i++) {
        const uint32_t bits = rng() >> (rng() % 32);
        const int value = static_cast<int>(rng() % 2 ? bits : 0u - bits);
        ExpectSame(128, "%d,%ld", value, static_cast<long>(value));
        ExpectSame(128, "%u,%lu", bits, static_cast<unsigned long>(bits));
        ExpectSame(128, "%X,%lX,%x", bits, static_cast<unsigned long>(bits), bits);
        ExpectSame(128, "%06X,%06lx,%04u,%03lu", bits, static_cast<unsigned long>(bits), bits % 10000,
                   static_cast<unsigned long>(bits));
        ExpectSame(128, "%0*lu|%05d", static_cast<int>(rng() % 9), static_cast<unsigned long>(bits), value);
    }
    for (int value : {0, 1, -1, 9, 10, -10, INT_MAX, INT_MIN}) ExpectSame(128, "%d %04d", value, value);
    ExpectSame(128, "%ld %lu", LONG_MIN, ULONG_MAX);
}

TEST(TextFormat, FloatsAreRoundedAsPrintfDoes) {
    std::mt19937 rng(2);
    std::uniform_real_distribution<float> any(-1000.0f, 1000.0f);
    for (int i = 0; i < 300000; i++) {
        const float value = any(rng);
        ExpectSame(128, "%.0f,%.1f,%.2f,%.3f", value, value, value, value);
    }
    for (int i = -40000; i <= 40000; i++) {  // Ties and what is next to them.
        const float tie = static_cast<float>(i) / 16.0f;
        for (float value : {tie, std::nextafter(tie, 1e9f), std::nextafter(tie, -1e9f)})
            ExpectSame(128, "%.0f,%.1f,%.2f,%.3f", value, value, value, value);
    }
    for (float value :
         {0.0f, -0.0f, -0.04f, -0.4f, 359.95f, 359.5f, 1e6f, -1e6f, 3e9f, 1e30f, 1e-30f, INFINITY, -INFINITY, NAN}) {
        ExpectSame(128, "%.0f,%.1f", value, value);
    }
    ExpectSame(128, "%.1f", 0.1);  // Doubles that aren't floats.
    ExpectSame(128, "%.1f", 0.25000000000000006);
}

TEST(TextFormat, TextAndShortBuffers) {
    for (size_t buf_len : {0, 1, 2, 5, 11, 12, 13, 14, 128}) {
        ExpectSame(buf_len, "%s,%c%d;%s", "N61ZP", 'A', 3, "");
        ExpectSame(buf_len, "plain text");
        ExpectSame(buf_len, "%.1f,%06X", 359.96f, 0xBEE001u);
        ExpectSame(buf_len, "");
    }
}

TEST(TextFormat, AnythingElseGoesToSnprintf) {
    ExpectSame(128, "%5d|%-5d|%+d|%%", 42, 42, 42);
    ExpectSame(128, "%d %10s|%.3s", 7, "abc", "abcdef");
    ExpectSame(128, "%f %g %e", 1.5, 1.5, 1.5);
    ExpectSame(128, "%.4f %.5f", 1.23456f, 1.23456f);
    ExpectSame(128, "%lld %zu %o", 1ll << 40, sizeof(int), 8u);
    ExpectSame(20, "%d and a long tail %i", 1, 2);
}

}  // namespace
