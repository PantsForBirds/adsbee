#include "esp32_health_monitor.hh"

#include <cstring>
#include <initializer_list>

#include "esp_attr.h"
#include "esp_cpu_utils.h"
#include "esp_debug_helpers.h"
#include "esp_heap_caps.h"
#include "esp_private/panic_internal.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "xtensa_context.h"

using ESP32Health::Health;
using ESP32Health::PanicRecord;

extern "C" {
// esp_system panic.c: set for abort() (and the task watchdog's abort), with the abort text.
extern bool g_panic_abort;
extern char* g_panic_abort_details;
// The real panic handler; this file wraps it (-Wl,--wrap=esp_panic_handler in main/CMakeLists.txt).
void __real_esp_panic_handler(panic_info_t* info);
void __wrap_esp_panic_handler(panic_info_t* info);
esp_reset_reason_t esp_reset_reason_get_hint(void);
}

namespace {

constexpr uint32_t kRtcMagic = 0x504E4352;  // "PNCR"
constexpr const char* kNvsNamespace = "esp_health";
constexpr uint32_t kInternalCaps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

// Survives the panic reset (not a power-on or a chip reset through EN: then the magic or the checksum fails).
struct RtcPanic {
    uint32_t magic;
    PanicRecord rec;
    uint32_t sum;
};
RTC_NOINIT_ATTR RtcPanic rtc_panic;

uint32_t Sum(const PanicRecord& r) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(&r);
    uint32_t s = 0x811C9DC5;
    for (size_t i = 0; i < sizeof(r); i++) s = (s ^ p[i]) * 16777619u;  // FNV-1a
    return s;
}

// Main-loop state (written by the main task, read by the SPI task, the watchdog ISR and the panic handler).
TaskHandle_t main_task = nullptr;
volatile uint8_t stage = ESP32Health::kStageBoot;
volatile int64_t stage_since_us = 0;
volatile int64_t pass_start_us = 0;
volatile int64_t last_pass_done_us = 0;
volatile uint32_t pass_max_ms = 0;
volatile uint8_t pass_max_stage = ESP32Health::kStageBoot;
uint32_t pass_longest_step_ms = 0;  // in the current pass
uint8_t pass_longest_step_stage = ESP32Health::kStageBoot;

volatile uint16_t timeouts[ESP32Health::kNumSites] = {};
volatile uint8_t last_timeout_site = ESP32Health::kSiteNone;
volatile uint32_t last_timeout_ms = 0;
volatile uint8_t stall_stage = ESP32Health::kStageBoot;
uint16_t boot_count = 0;

// This boot's reset or the one kept in NVS. Allocated only when there is one (PSRAM if present): a board that never
// panicked keeps only this pointer in internal RAM (t-0545). Written by the main task, read by the SPI task.
PanicRecord* volatile last_panic = nullptr;
bool rtc_panic_pending = false;  // last_panic came from RTC memory and is not in NVS yet

void KeepPanic(const PanicRecord& r) {
    if (last_panic == nullptr) {
        void* p = heap_caps_malloc(sizeof(PanicRecord), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (p == nullptr) p = heap_caps_malloc(sizeof(PanicRecord), MALLOC_CAP_8BIT);
        if (p == nullptr) return;
        memcpy(p, &r, sizeof(r));
        last_panic = static_cast<PanicRecord*>(p);
    } else {
        memcpy(last_panic, &r, sizeof(r));
    }
}
bool nvs_done = false;
constexpr int64_t kNvsDelayUs = 60LL * 1000000;  // NVS work this long after boot (not during start-up)

uint32_t NowMs() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

uint16_t MainStackFreeMin() {
    // ESP-IDF counts stack in bytes.
    return main_task ? static_cast<uint16_t>(uxTaskGetStackHighWaterMark(main_task)) : 0;
}

void CopyStr(char* dst, size_t len, const char* a, const char* b = nullptr) {
    size_t o = 0;
    for (const char* s : {a, b}) {
        if (!s) continue;
        if (o && o + 1 < len) dst[o++] = ' ';
        while (*s && o + 1 < len) dst[o++] = *s++;
    }
    dst[o] = 0;
}

}  // namespace

// Runs in the panic handler: no locks, no heap, no logging; only fills RTC memory.
extern "C" void __wrap_esp_panic_handler(panic_info_t* info) {
    PanicRecord& r = rtc_panic.rec;
    memset(&r, 0, sizeof(r));
    r.valid = 1;
    r.boot_count = boot_count;
    r.uptime_ms = NowMs();
    r.core = static_cast<uint8_t>(info->core);
    const bool twdt = esp_reset_reason_get_hint() == ESP_RST_TASK_WDT;
    r.exception = static_cast<uint8_t>(twdt ? PANIC_EXCEPTION_TWDT : g_panic_abort ? PANIC_EXCEPTION_ABORT : info->exception);
    r.pc = reinterpret_cast<uint32_t>(info->addr);
    const XtExcFrame* frame = static_cast<const XtExcFrame*>(info->frame);
    if (frame) {
        r.exc_cause = static_cast<uint32_t>(frame->exccause);
        r.exc_vaddr = static_cast<uint32_t>(frame->excvaddr);
        if (!r.pc) r.pc = static_cast<uint32_t>(frame->pc);
    }
    TaskHandle_t t = xTaskGetCurrentTaskHandleForCore(info->core);
    if (t) CopyStr(r.task, sizeof(r.task), pcTaskGetName(t));
    if (g_panic_abort && g_panic_abort_details) {
        CopyStr(r.reason, sizeof(r.reason), g_panic_abort_details);
    } else {
        CopyStr(r.reason, sizeof(r.reason), info->reason, info->description);
    }
    r.stage = stage;
    r.main_loop_age_ms = last_pass_done_us ? static_cast<uint32_t>((esp_timer_get_time() - last_pass_done_us) / 1000) : 0;
    r.main_stack_free_min = MainStackFreeMin();
    r.last_timeout_site = last_timeout_site;
    if (frame) {
        esp_backtrace_frame_t bf = {.pc = static_cast<uint32_t>(frame->pc), .sp = static_cast<uint32_t>(frame->a1),
                                    .next_pc = static_cast<uint32_t>(frame->a0), .exc_frame = frame};
        int n = 0;
        r.bt[n++] = esp_cpu_process_stack_pc(bf.pc);
        while (n < PanicRecord::kMaxBacktrace && bf.next_pc != 0 && esp_backtrace_get_next_frame(&bf)) {
            r.bt[n++] = esp_cpu_process_stack_pc(bf.pc);
        }
        r.bt_depth = static_cast<uint8_t>(n);
    }
    rtc_panic.sum = Sum(r);
    rtc_panic.magic = kRtcMagic;
    __real_esp_panic_handler(info);
}

// Task watchdog ISR (warn-only in release, before the abort in a build with CONFIG_ESP_TASK_WDT_PANIC): note a main
// loop stall and where it is stuck. Called for any watched task; only a stale main loop counts.
extern "C" void esp_task_wdt_isr_user_handler(void) {
    const int64_t now = esp_timer_get_time();
    if (last_pass_done_us == 0 || now - last_pass_done_us < (CONFIG_ESP_TASK_WDT_TIMEOUT_S * 1000000LL) - 1000000) return;
    stall_stage = stage;
    if (timeouts[ESP32Health::kSiteTaskWdt] < UINT16_MAX) timeouts[ESP32Health::kSiteTaskWdt] = timeouts[ESP32Health::kSiteTaskWdt] + 1;
    last_timeout_site = ESP32Health::kSiteTaskWdt;
    last_timeout_ms = static_cast<uint32_t>(now / 1000);
}

namespace Esp32HealthMonitor {

void Init() {
    main_task = xTaskGetCurrentTaskHandle();
    const int64_t now = esp_timer_get_time();
    stage_since_us = now;
    pass_start_us = now;
    // A panic record the last reset left in RTC memory: readable right away, from RAM. NVS is not touched at boot: an
    // NVS write during start-up (Wi-Fi / lwIP coming up) left the heap corrupted and the ESP32 in a panic loop on
    // board 1 (t-0532 bisect, v-nonvs). PersistToNvs() does it from the main loop once start-up is long over.
    const esp_reset_reason_t reason = esp_reset_reason();
    const bool panic_reset = reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT || reason == ESP_RST_TASK_WDT ||
                             reason == ESP_RST_WDT;
    if (rtc_panic.magic == kRtcMagic && rtc_panic.sum == Sum(rtc_panic.rec) && panic_reset) {
        PanicRecord rec = rtc_panic.rec;
        rec.this_boot = 1;
        KeepPanic(rec);
        rtc_panic_pending = last_panic != nullptr;
    }
    rtc_panic.magic = 0;  // consumed (or stale); a new panic writes a new record
}

namespace {

// Main task, once, kNvsDelayMs after boot: count the boot, keep this boot's panic record (if any) in NVS, or load the
// last one kept there.
void PersistToNvs() {
    nvs_handle_t h;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &h) != ESP_OK) return;
    uint16_t boots = 0;
    nvs_get_u16(h, "boots", &boots);
    boot_count = boots < UINT16_MAX ? boots + 1 : boots;
    nvs_set_u16(h, "boots", boot_count);
    PanicRecord stored = {};
    size_t len = sizeof(stored);
    if (nvs_get_blob(h, "panic", &stored, &len) != ESP_OK || len != sizeof(stored)) {
        memset(&stored, 0, sizeof(stored));
    }
    if (rtc_panic_pending) {
        PanicRecord rec = *last_panic;
        rec.count = stored.count < UINT16_MAX ? stored.count + 1 : stored.count;
        rec.this_boot = 0;
        nvs_set_blob(h, "panic", &rec, sizeof(rec));
        rec.this_boot = 1;
        KeepPanic(rec);
    } else if (stored.valid) {
        stored.this_boot = 0;
        KeepPanic(stored);
    }
    nvs_commit(h);
    nvs_close(h);
}

}  // namespace

void SetStage(uint8_t s) {
    const int64_t now = esp_timer_get_time();
    const uint32_t step_ms = static_cast<uint32_t>((now - stage_since_us) / 1000);
    if (stage != ESP32Health::kStageDelay && step_ms > pass_longest_step_ms) {
        pass_longest_step_ms = step_ms;
        pass_longest_step_stage = stage;
    }
    stage = s;
    stage_since_us = now;
    if (s == ESP32Health::kStageDelay) {  // the pass's work is done; the delay doesn't count
        const uint32_t pass_ms = static_cast<uint32_t>((now - pass_start_us) / 1000);
        if (pass_ms > pass_max_ms) {
            pass_max_ms = pass_ms;
            pass_max_stage = pass_longest_step_stage;
        }
    }
}

void PassDone() {
    const int64_t now = esp_timer_get_time();
    last_pass_done_us = now;
    pass_start_us = now;
    if (!nvs_done && now >= kNvsDelayUs) {
        nvs_done = true;
        PersistToNvs();
    }
    pass_longest_step_ms = 0;
    // The main loop on the task watchdog from its first pass (init may take longer): a stuck loop is reported
    // (release: warning + record) or reset (CONFIG_ESP_TASK_WDT_PANIC, the diagnosis build) instead of freezing
    // silently. Fed once per pass.
    static bool subscribed = false;
    if (!subscribed) subscribed = esp_task_wdt_add(nullptr) == ESP_OK;
    esp_task_wdt_reset();
}

void NoteTimeout(uint8_t site) {
    if (site >= ESP32Health::kNumSites) return;
    if (timeouts[site] < UINT16_MAX) timeouts[site] = timeouts[site] + 1;
    last_timeout_site = site;
    last_timeout_ms = NowMs();
}

uint16_t TimeoutCount(uint8_t site) { return site < ESP32Health::kNumSites ? timeouts[site] : 0; }

void GetHealth(Health& h) {
    memset(&h, 0, sizeof(h));
    const int64_t now = esp_timer_get_time();
    h.uptime_ms = static_cast<uint32_t>(now / 1000);
    h.main_loop_age_ms = last_pass_done_us ? static_cast<uint32_t>((now - last_pass_done_us) / 1000) : h.uptime_ms;
    h.main_loop_stage = stage;
    h.main_loop_max_ms = pass_max_ms;
    h.main_loop_max_stage = pass_max_stage;
    h.main_stack_size = CONFIG_ESP_MAIN_TASK_STACK_SIZE;
    h.main_stack_free_min = MainStackFreeMin();
    h.heap_internal_free = heap_caps_get_free_size(kInternalCaps);
    h.heap_internal_min_free = heap_caps_get_minimum_free_size(kInternalCaps);
    h.heap_internal_largest = heap_caps_get_largest_free_block(kInternalCaps);
    for (int i = 0; i < ESP32Health::kNumSites; i++) h.timeouts[i] = timeouts[i];
    h.last_timeout_site = last_timeout_site;
    h.last_timeout_uptime_ms = last_timeout_ms;
    h.stall_stage = stall_stage;
    h.boot_count = boot_count;
}

void GetPanicRecord(PanicRecord& out) {
    const PanicRecord* p = last_panic;
    if (p) out = *p;
    else memset(&out, 0, sizeof(out));
}

}  // namespace Esp32HealthMonitor
