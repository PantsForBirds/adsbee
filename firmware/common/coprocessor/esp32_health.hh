#pragma once
// ESP32 health and crash record, ESP32 -> RP2040 (t-0532).
//
// The ESP32's console is its USB-Serial-JTAG port, which nothing reads in the field, so a panic backtrace or a hung
// main task is otherwise invisible. The ESP32 keeps:
//   - live health (ObjectDictionary::kAddrESP32Health, AT+DEVICE_INFO?): uptime, when the main loop last finished a
//     pass and which stage it is in, the main task's stack low-water mark, the internal heap low-water mark, and a
//     count of every bounded wait that timed out, by site;
//   - a panic record (in ESP32RebootInfo, AT+ESP32_REBOOT_INFO?): written by the panic handler into RTC memory that
//     survives the panic reset, copied to NVS at the next boot so it also survives a power cycle: PC, exception
//     cause and address, task, abort / panic text, backtrace, and the main loop's stage at the time.
// Layout rules as in gnss_diag.hh: packed, both chips build it from this header.
#include <cstdint>

namespace ESP32Health {

// A bounded wait that gave up. Each one recovers (skips the work and re-initialises the peripheral or bus) instead of
// freezing the main task.
enum Site : uint8_t {
    kSiteNone = 0,
    kSiteEpdBusy,        // e-paper BUSY stayed high past its limit
    kSiteSpiBus,         // the EPD / IMU SPI bus was held past its limit
    kSiteI2c,            // an I2C transaction timed out (bus reset follows)
    kSiteLedRmt,         // the status-LED RMT transfer did not finish
    kSiteConsoleMutex,   // the network console queue mutex (UI Wi-Fi switch)
    kSiteBoardIdentity,  // the part code read from the RP2040 failed (retried)
    kSiteTaskWdt,        // the main loop missed the task watchdog (30 s): a stall, not a bounded wait
    kNumSites
};
inline const char* SiteName(uint8_t s) {
    static const char* const kNames[kNumSites] = {"none", "EPD_BUSY", "SPI_BUS", "I2C", "LED_RMT", "CONSOLE_MUTEX",
                                                  "BOARD_ID", "TASK_WDT"};
    return s < kNumSites ? kNames[s] : "?";
}

// Where the main task is (app_main loop and the ADSBee Winglet's WingletApp::Update). Set before each step, so a hang
// or a panic names the step that never returned.
enum Stage : uint8_t {
    kStageBoot = 0,
    kStageServer,     // adsbee_server.Update()
    kStageMlat,       // esp32_mlat_sync.Update()
    kStageDelay,      // vTaskDelay between passes
    kStageWLight,     // Winglet: ambient light + front light
    kStageWButtons,   // GPIO expander B (buttons)
    kStageWSelfTest,  // AT+WINGLET_TEST
    kStageWEnv,       // CO / AHT20 / barometer
    kStageWFusion,    // IMU + magnetometer fusion
    kStageWPower,     // charger + fuel gauge
    kStageWSd,        // microSD hot-plug
    kStageWKeys,      // key handling
    kStageWBuzzer,    // buzzer sweep
    kStageWTerrain,   // terrain tiles (SD reads)
    kStageWGnssDiag,  // GNSS diagnostics request
    kStageWUi,        // UI model update
    kStageWLeds,      // status LEDs (RMT)
    kStageWEpdDraw,   // draw the screen into the canvas
    kStageWEpdPush,   // push the frame to the e-paper
    kStageWEpdRecover,  // e-paper re-initialisation after a timeout
    kNumStages
};
inline const char* StageName(uint8_t s) {
    static const char* const kNames[kNumStages] = {
        "boot",       "server",   "mlat",    "delay", "light",  "buttons", "self_test", "env",
        "fusion",     "power",    "sd",      "keys",  "buzzer", "terrain", "gnss_diag", "ui",
        "leds",       "epd_draw", "epd_push", "epd_recover"};
    return s < kNumStages ? kNames[s] : "?";
}

// Live health, read on demand (kAddrESP32Health).
struct __attribute__((packed)) Health {
    uint32_t uptime_ms;
    uint32_t main_loop_age_ms;      // since the main loop last finished a pass
    uint8_t main_loop_stage;        // Stage the main task is in now
    uint32_t main_loop_max_ms;      // longest pass since boot (the delay excluded)
    uint8_t main_loop_max_stage;    // the stage that pass spent its longest step in
    uint16_t main_stack_size;       // bytes
    uint16_t main_stack_free_min;   // bytes, low-water mark since boot
    uint32_t heap_internal_free;    // bytes
    uint32_t heap_internal_min_free;  // bytes, low-water mark since boot
    uint32_t heap_internal_largest;   // bytes
    uint16_t timeouts[kNumSites];   // bounded waits that gave up, by site (saturating)
    uint8_t last_timeout_site;
    uint32_t last_timeout_uptime_ms;
    uint8_t stall_stage;            // main loop Stage at the last task watchdog stall (kSiteTaskWdt)
    uint16_t boot_count;            // ESP32 boots recorded in NVS (0 if NVS is unavailable)
};

// The last panic (kept in RTC memory across the panic reset, then in NVS).
struct __attribute__((packed)) PanicRecord {
    static constexpr int kMaxBacktrace = 16;
    uint8_t valid;          // 1 = a record is present
    uint8_t this_boot;      // 1 = the panic caused the reset that started this boot
    uint16_t count;         // panics recorded since NVS was erased (saturating)
    uint16_t boot_count;    // the ESP32 boot (see Health::boot_count) in which it panicked
    uint32_t uptime_ms;     // how long that boot had run
    uint8_t core;
    uint8_t exception;      // panic_exception_t: 0 debug (watchpoint / stack canary), 1 interrupt WDT, 2 task WDT,
                            // 3 abort, 4 fault (an exception: see exc_cause)
    uint32_t exc_cause;     // Xtensa EXCCAUSE (fault) or debug cause
    uint32_t pc;
    uint32_t exc_vaddr;
    char task[16];          // task running on that core
    char reason[96];        // abort() details or the panic reason, truncated
    uint8_t stage;          // main task Stage at the time
    uint32_t main_loop_age_ms;
    uint16_t main_stack_free_min;
    uint8_t last_timeout_site;
    uint8_t bt_depth;
    uint32_t bt[kMaxBacktrace];  // return addresses: xtensa-esp32s3-elf-addr2line -pfiaC -e adsbee_esp.elf <addr>...
};

inline const char* ExceptionName(uint8_t e) {
    static const char* const kNames[] = {"DEBUG", "INT_WDT", "TASK_WDT", "ABORT", "FAULT"};
    return e < sizeof(kNames) / sizeof(kNames[0]) ? kNames[e] : "?";
}

}  // namespace ESP32Health
