#include "esp32_self_test.hh"

#include <cctype>
#include <cstdlib>
#include <cstring>

#include "comms.hh"  // CONSOLE_*
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "object_dictionary.hh"

namespace {

constexpr const char* kTag = "ESP32_TEST";
constexpr uint32_t kTaskStackBytes = 4096;
constexpr UBaseType_t kTaskPriority = 1;  // Below everything that matters; idle-level work.
constexpr uint32_t kDefaultCycles = 20;
constexpr uint32_t kMaxCycles = 500;  // Each cycle is one small NVS entry: 500 is about 4 NVS pages of wear.
constexpr uint32_t kDefaultPsramKb = 256;
constexpr uint32_t kInternalKb = 16;
constexpr const char* kNvsNamespace = "esp_selftest";

uint32_t Pattern(uint32_t seed, size_t i) { return seed ^ (static_cast<uint32_t>(i) * 2654435761u); }

struct Region {
    const char* name;
    uint32_t* buf = nullptr;
    size_t words = 0;
    uint32_t seed = 0;
    size_t bad = 0;
    uint32_t* first_bad = nullptr;
    uint32_t first_bad_value = 0;
};

void Fill(Region& r) {
    for (size_t i = 0; i < r.words; i++) r.buf[i] = Pattern(r.seed, i);
}

// Counts changed words; keeps the first one.
size_t Verify(Region& r) {
    size_t bad = 0;
    for (size_t i = 0; i < r.words; i++) {
        if (r.buf[i] != Pattern(r.seed, i)) {
            if (r.bad == 0 && bad == 0) {
                r.first_bad = &r.buf[i];
                r.first_bad_value = r.buf[i];
            }
            bad++;
        }
    }
    r.bad += bad;
    return bad;
}

void ReportFirstBad(const Region& r) {
    if (!r.bad) return;
    // 16 bytes from the first changed word: hex and as text. Printable text here is flash content (strings, web
    // pages) showing up in RAM.
    const uint8_t* p = reinterpret_cast<const uint8_t*>(r.first_bad);
    const size_t avail = (reinterpret_cast<const uint8_t*>(r.buf + r.words) - p);
    const size_t n = avail < 16 ? avail : 16;
    char hex[16 * 3 + 1] = {0};
    char txt[16 + 1] = {0};
    int printable = 0;
    for (size_t i = 0; i < n; i++) {
        snprintf(hex + 3 * i, 4, "%02x ", p[i]);
        const bool pr = p[i] >= 0x20 && p[i] < 0x7f;
        printable += pr;
        txt[i] = pr ? static_cast<char>(p[i]) : '.';
    }
    CONSOLE_ERROR(kTag, "FLASH_RAM %s: %u changed words, first at %p = 0x%08lx; bytes %s'%s'%s", r.name,
                  static_cast<unsigned>(r.bad), r.first_bad, static_cast<unsigned long>(r.first_bad_value), hex, txt,
                  printable >= 12 ? " (looks like TEXT: flash content in RAM)" : "");
}

void RunFlashRam(uint32_t cycles, uint32_t psram_kb) {
    if (cycles == 0) cycles = kDefaultCycles;
    if (cycles > kMaxCycles) cycles = kMaxCycles;
    if (psram_kb == 0) psram_kb = kDefaultPsramKb;

    Region ps{.name = "PSRAM", .seed = 0x5A000000u};
    Region in{.name = "internal RAM", .seed = 0x3C000000u};
    const size_t psram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    if (psram_free > 0) {
        size_t bytes = psram_kb * 1024;
        if (bytes > psram_free / 2) bytes = psram_free / 2;  // Leave the rest to the application.
        ps.buf = static_cast<uint32_t*>(heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM));
        ps.words = ps.buf ? bytes / 4 : 0;
    }
    in.buf = static_cast<uint32_t*>(heap_caps_malloc(kInternalKb * 1024, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    in.words = in.buf ? kInternalKb * 1024 / 4 : 0;
    if (!in.buf) {
        CONSOLE_ERROR(kTag, "FLASH_RAM: not enough internal RAM for the %u KB test buffer.",
                      static_cast<unsigned>(kInternalKb));
        heap_caps_free(ps.buf);
        return;
    }
    CONSOLE_WARNING(kTag, "FLASH_RAM: %u NVS write cycles; pattern in %u KB PSRAM%s and %u KB internal RAM.",
                    static_cast<unsigned>(cycles), static_cast<unsigned>(ps.words * 4 / 1024),
                    psram_free ? "" : " (no PSRAM)", static_cast<unsigned>(kInternalKb));

    const int64_t t0 = esp_timer_get_time();
    Fill(ps);
    Fill(in);
    const bool heap_ok_before = heap_caps_check_integrity_all(true);
    size_t bad_before = Verify(ps) + Verify(in);  // Sanity: the pattern reads back before any flash write.

    nvs_handle_t h;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &h);
    uint32_t done = 0, failed_cycle = 0, nvs_errors = 0;
    int64_t commit_max_us = 0, commit_total_us = 0;
    if (err != ESP_OK) {
        CONSOLE_ERROR(kTag, "FLASH_RAM: nvs_open failed: %s", esp_err_to_name(err));
    } else {
        uint32_t counter = 0;
        nvs_get_u32(h, "count", &counter);
        for (uint32_t c = 1; c <= cycles && bad_before == 0; c++) {
            const int64_t w0 = esp_timer_get_time();
            // A value that changes every cycle: NVS skips a write of an unchanged value.
            if (nvs_set_u32(h, "count", ++counter) != ESP_OK || nvs_commit(h) != ESP_OK) nvs_errors++;
            const int64_t dt = esp_timer_get_time() - w0;
            commit_total_us += dt;
            if (dt > commit_max_us) commit_max_us = dt;
            done = c;
            if (Verify(ps) + Verify(in) != 0) {
                failed_cycle = c;
                break;
            }
        }
        nvs_close(h);
    }
    const bool heap_ok_after = heap_caps_check_integrity_all(true);
    const int64_t total_ms = (esp_timer_get_time() - t0) / 1000;

    const bool pass = bad_before == 0 && ps.bad == 0 && in.bad == 0 && heap_ok_before && heap_ok_after &&
                      err == ESP_OK && nvs_errors == 0;
    ReportFirstBad(ps);
    ReportFirstBad(in);
    if (pass) {
        CONSOLE_WARNING(kTag,
                        "FLASH_RAM PASS: %lu NVS writes, RAM unchanged, heap intact. Commit %lu ms avg, %lu ms max; "
                        "%lld ms total.",
                        static_cast<unsigned long>(done),
                        static_cast<unsigned long>(done ? commit_total_us / done / 1000 : 0),
                        static_cast<unsigned long>(commit_max_us / 1000), total_ms);
    } else {
        CONSOLE_ERROR(kTag,
                      "FLASH_RAM FAIL: %s%lu of %lu NVS writes done; PSRAM %u, internal %u changed words; heap %s before, "
                      "%s after; NVS errors %lu. Commit max %lu ms; %lld ms total.",
                      bad_before ? "pattern wrong before any write; " : "", static_cast<unsigned long>(done),
                      static_cast<unsigned long>(cycles), static_cast<unsigned>(ps.bad), static_cast<unsigned>(in.bad),
                      heap_ok_before ? "intact" : "CORRUPT", heap_ok_after ? "intact" : "CORRUPT",
                      static_cast<unsigned long>(nvs_errors), static_cast<unsigned long>(commit_max_us / 1000),
                      total_ms);
        if (failed_cycle) {
            CONSOLE_ERROR(kTag, "FLASH_RAM: RAM changed during write %lu.", static_cast<unsigned long>(failed_cycle));
        }
    }
    heap_caps_free(ps.buf);
    heap_caps_free(in.buf);
}

void Run(char* command) {
    // "<TEST>[,<arg>...]"
    char* save = nullptr;
    char* test = strtok_r(command, ",", &save);
    uint32_t args[2] = {0, 0};
    for (int i = 0; i < 2; i++) {
        char* a = strtok_r(nullptr, ",", &save);
        if (!a) break;
        args[i] = static_cast<uint32_t>(strtoul(a, nullptr, 10));
    }
    if (test == nullptr || strcasecmp(test, "HELP") == 0) {
        CONSOLE_WARNING(kTag,
                        "Tests: FLASH_RAM[,<cycles 1-%u, default %u>[,<psram_kb, default %u>]]: RAM pattern across NVS "
                        "writes (flash write corrupting RAM).",
                        static_cast<unsigned>(kMaxCycles), static_cast<unsigned>(kDefaultCycles),
                        static_cast<unsigned>(kDefaultPsramKb));
    } else if (strcasecmp(test, "FLASH_RAM") == 0) {
        RunFlashRam(args[0], args[1]);
    } else {
        CONSOLE_ERROR(kTag, "Unknown test '%s'; AT+ESP32_TEST=HELP lists them.", test);
    }
}

void TestTask(void*) {
    ObjectDictionary::ESP32TestRequest request;
    while (true) {
        if (xQueueReceive(object_dictionary.esp32_test_request_queue, &request, portMAX_DELAY) == pdTRUE) {
            request.command[ObjectDictionary::ESP32TestRequest::kCommandMaxLen] = '\0';
            Run(request.command);
        }
    }
}

}  // namespace

namespace Esp32SelfTest {

void Init() {
    object_dictionary.esp32_test_request_queue = xQueueCreate(1, sizeof(ObjectDictionary::ESP32TestRequest));
    if (object_dictionary.esp32_test_request_queue == nullptr ||
        xTaskCreatePinnedToCoreWithCaps(TestTask, "esp32_test", kTaskStackBytes, nullptr, kTaskPriority, nullptr,
                                        tskNO_AFFINITY, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) != pdPASS) {
        CONSOLE_ERROR(kTag, "Self-test task not started.");
    }
}

}  // namespace Esp32SelfTest
