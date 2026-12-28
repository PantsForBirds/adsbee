#pragma once

#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <type_traits>

/**
 * snprintf() for the report lines, several times faster: the same characters and the same return value. It handles %s,
 * %c, %d, %u, %x, %X (also with 'l' and as %0<width>) and %.<0 to 3>f of values that fit a float. A format with
 * anything else goes to vsnprintf() as a whole.
 */
__attribute__((format(printf, 3, 4))) inline int FormatText(char* buf, size_t buf_len, const char* format, ...) {
    va_list args, all_args;
    va_start(args, format);
    va_copy(all_args, args);
    size_t len = 0;  // As snprintf(), counts what doesn't fit, too.
    auto put = [&](char c) {
        if (len + 1 < buf_len) buf[len] = c;
        len++;
    };
    auto put_number = [&](auto magnitude, unsigned base, const char* digits, bool negative, int width) {
        char reversed[24];
        int num_digits = 0;
        do {
            reversed[num_digits++] = digits[magnitude % base];
            magnitude /= base;
        } while (magnitude != 0);
        if (negative) put('-');
        for (int i = num_digits + (negative ? 1 : 0); i < width; i++) put('0');
        while (num_digits > 0) put(reversed[--num_digits]);
    };
    // 32-bit divisions are much faster on the microcontrollers.
    auto put_integer = [&](unsigned long magnitude, unsigned base, const char* digits, bool negative, int width) {
        if (magnitude <= UINT32_MAX) {
            put_number(static_cast<uint32_t>(magnitude), base, digits, negative, width);
        } else {
            put_number(magnitude, base, digits, negative, width);
        }
    };

    bool supported = true;
    for (const char* p = format; *p != '\0' && supported; p++) {
        if (*p != '%') {
            put(*p);
            continue;
        }
        p++;
        int width = 0;
        int decimals = -1;
        bool is_long = false;
        if (*p == '0') {
            p++;
            if (*p == '*') {
                width = va_arg(args, int);
                p++;
            }
            while (*p >= '0' && *p <= '9') width = 10 * width + (*p++ - '0');
        } else if (*p == '.' && p[1] >= '0' && p[1] <= '3') {
            decimals = p[1] - '0';
            p += 2;
        }
        if (*p == 'l' && decimals < 0) {
            is_long = true;
            p++;
        }
        if (decimals >= 0 && *p != 'f') {
            supported = false;
            break;
        }
        switch (*p) {
            case 'd': {
                const long value = is_long ? va_arg(args, long) : va_arg(args, int);
                put_integer(value < 0 ? 0ul - static_cast<unsigned long>(value) : static_cast<unsigned long>(value), 10,
                            "0123456789", value < 0, width);
                break;
            }
            case 'u':
            case 'x':
            case 'X': {
                const unsigned long value = is_long ? va_arg(args, unsigned long) : va_arg(args, unsigned int);
                put_integer(value, *p == 'u' ? 10 : 16, *p == 'x' ? "0123456789abcdef" : "0123456789ABCDEF", false,
                            width);
                break;
            }
            case 's': {
                const char* text = va_arg(args, const char*);
                supported = text != nullptr && !is_long && width == 0;
                while (supported && *text != '\0') put(*text++);
                break;
            }
            case 'c':
                supported = !is_long && width == 0;
                if (supported) put(static_cast<char>(va_arg(args, int)));
                break;
            case 'f': {
                static constexpr uint16_t kScales[] = {1, 10, 100, 1000};
                const double value = decimals >= 0 ? va_arg(args, double) : 0.0;
                const float as_float = static_cast<float>(value);
                // A float times the scale is exact in a double, so the rounding is, too. Not for NaN.
                supported =
                    decimals >= 0 && static_cast<double>(as_float) == value && as_float > -1e6f && as_float < 1e6f;
                if (!supported) break;
                const bool negative = __builtin_signbit(as_float);
                const double scaled = (negative ? -value : value) * kScales[decimals];
                uint32_t units = static_cast<uint32_t>(scaled);
                const double rest = scaled - units;
                if (rest > 0.5 || (rest == 0.5 && (units & 1) != 0)) units++;  // Halves to even, as printf.
                put_integer(units / kScales[decimals], 10, "0123456789", negative, 0);
                if (decimals > 0) {
                    put('.');
                    put_integer(units % kScales[decimals], 10, "0123456789", false, decimals);
                }
                break;
            }
            default:
                supported = false;
        }
    }
    int result = static_cast<int>(len);
    if (!supported) {
        result = vsnprintf(buf, buf_len, format, all_args);
    } else if (buf_len > 0) {
        buf[len < buf_len ? len : buf_len - 1] = '\0';
    }
    va_end(all_args);
    va_end(args);
    return result;
}
