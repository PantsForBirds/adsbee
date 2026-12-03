#include "peripherals/winglet_self_test.hh"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <strings.h>  // strcasecmp

#include "comms.hh"
#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "object_dictionary.hh"
#include "peripherals/aht20.hh"
#include "peripherals/ltr_329.hh"
#include "peripherals/spa06_003.hh"
#include "peripherals/winglet_spi_bus.hh"
#include "sdmmc_cmd.h"

namespace {

constexpr int kMaxArgs = 4;

const char* PassFail(bool pass) { return pass ? "PASS" : "FAIL"; }

uint32_t ArgOr(char* args[], int num_args, int index, uint32_t default_value) {
    if (index >= num_args || args[index] == nullptr || args[index][0] == '\0') return default_value;
    return strtoul(args[index], nullptr, 0);
}

int64_t NowUs() { return esp_timer_get_time(); }

}  // namespace

void WingletSelfTest::Run(const char* command) {
    char buf[ObjectDictionary::WingletTestRequest::kCommandMaxLen + 1];
    strncpy(buf, command, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    // Split "<test>,<arg>,<arg>...".
    char* tokens[kMaxArgs + 1] = {};
    int num_tokens = 0;
    char* save = nullptr;
    for (char* tok = strtok_r(buf, ",", &save); tok != nullptr && num_tokens <= kMaxArgs;
         tok = strtok_r(nullptr, ",", &save)) {
        tokens[num_tokens++] = tok;
    }
    if (num_tokens == 0) {
        Help();
        return;
    }
    for (char* c = tokens[0]; *c; c++) *c = toupper(static_cast<unsigned char>(*c));
    const char* test = tokens[0];
    char** args = tokens + 1;
    const int num_args = num_tokens - 1;

    CONSOLE_PRINTF("[WINGLET_TEST] %s\r\n", command);
    if (strcmp(test, "REV") == 0) {
        Rev();
    } else if (strcmp(test, "I2C") == 0) {
        I2cScan();
    } else if (strcmp(test, "BATT") == 0) {
        Battery();
    } else if (strcmp(test, "MAG") == 0) {
        Mag(ArgOr(args, num_args, 0, 20));
    } else if (strcmp(test, "IMU") == 0) {
        Imu(ArgOr(args, num_args, 0, 20));
    } else if (strcmp(test, "AHRS") == 0 && num_args >= 1 && strcasecmp(args[0], "STATS") == 0) {
        AhrsStats(num_args >= 2 && strcasecmp(args[1], "RESET") == 0);
    } else if (strcmp(test, "AHRS") == 0 && num_args >= 1 && strcasecmp(args[0], "GATE") == 0) {
        if (num_args >= 2) p_.fusion.SetNewTurnGate(strcasecmp(args[1], "NEW") == 0);
        CONSOLE_PRINTF("AHRS: unaided-turn gate %s (RAM only; OLD is the default)\r\n",
                       p_.fusion.NewTurnGate() ? "NEW (sustained one-way turn: 20 deg and 2 s one way)"
                                               : "OLD (turn rate > 0.6 deg/s for 4 s)");
    } else if (strcmp(test, "AHRS") == 0) {
        Ahrs(ArgOr(args, num_args, 0, 10));
    } else if (strcmp(test, "SD") == 0) {
        Sd(ArgOr(args, num_args, 0, 1024));
    } else if (strcmp(test, "BUZZER") == 0) {
        Beep(ArgOr(args, num_args, 0, 2700), ArgOr(args, num_args, 1, 500), ArgOr(args, num_args, 2, 0));
    } else if (strcmp(test, "SIREN") == 0) {
        Siren(ArgOr(args, num_args, 0, 3000));
    } else if (strcmp(test, "LIGHT") == 0) {
        Light(ArgOr(args, num_args, 0, 100), ArgOr(args, num_args, 1, 10));
    } else if (strcmp(test, "BUTTONS") == 0) {
        Buttons(ArgOr(args, num_args, 0, 15));
    } else if (strcmp(test, "EPD") == 0) {
        Epd(args, num_args);
    } else if (strcmp(test, "ALL") == 0) {
        Rev();
        I2cScan();
        Battery();
        Mag(20);
        Imu(20);
        Sd(256);
        Beep(2700, 300, 0);
    } else {
        Help();
    }
}

namespace {
void PrintEpdTuning(const DisplayEpdW21::Tuning& n, const char* suffix) {
    static const char* const kLuts[] = {"PLAIN", "REINF", "FAST5"};
    static const char* const kStyles[] = {"FIX", "NEW", "OLD"};
    static const char* const kFulls[] = {"NORMAL", "FAST", "INV"};
    CONSOLE_PRINTF("EPD: tuning STYLE=%s SKIND=%s SETTLE=%d PERFULL=%d FULL=%s,%d AFTERFULL=%s PWROFF=%d BORDER=%02X,%02X\r\n",
                   kStyles[(int)n.style], n.settle_kind == epd::SettleKind::kHold ? "HOLD" : "REDRIVE",
                   n.settle_passes, n.partials_per_full, kFulls[(int)n.full_mode],
                   n.full_mode == DisplayEpdW21::Tuning::FullMode::kInverse ? n.deep_every : n.full_temp_c,
                   n.reset_after_full ? "RESET" : (n.full_poweroff ? "OFF" : "KEEP"), n.part_poweroff ? 1 : 0,
                   n.full_border, n.part_border);
    CONSOLE_PRINTF("EPD: tuning PCTRL=%02X SCTRL=%02X LUT=%s FRAMES=%u\r\n", n.partial_ctrl, n.settle_ctrl,
                   n.lut < 0 ? "OTP" : kLuts[n.lut], n.lut_frames);
    static const char* const kAborts[] = {"OFF", "RST", "SWRST"};
    static const char* const kBases[] = {"TARGET", "PREV", "ALL"};
    CONSOLE_PRINTF("EPD: tuning PRESSEDGE=%s QUIET=%d SETTLEDLY=%d CLEANIDLE=%d ABORT=%s ABORTBASE=%s ABORTFULL=%s "
                   "ABORTKEY=%s ABORTGAP=%d ABORTRST=%d%s\r\n",
                   n.key_press_edge ? "ON" : "OFF", n.quiet_ms, n.settle_delay_ms, n.clean_idle_ms,
                   kAborts[(int)n.abort_mode], kBases[(int)n.abort_base], n.abort_full ? "ON" : "OFF", n.abort_key ? "ON" : "OFF", n.abort_gap_ms,
                   n.abort_rst_low_ms, suffix);
    CONSOLE_PRINTF("EPD: tuning PREEMPT=%s ATT LIVE=%s STEADY=%d RAMP=%d FORCE=%s AHEAD=%s KEYABORT=%s PERFULL=%d LUT=%s,%u\r\n",
                   n.key_preempt ? "ON" : "OFF", n.att_live ? "ON" : "OFF", n.att_threshold_cdeg, n.att_ramp_dps,
                   n.att_force ? "ON" : "OFF",
                   n.att_ahead ? "ON" : "OFF",
                   n.att_key_abort ? "ON" : "OFF", n.att_partials_per_full, n.att_lut < 0 ? "OTP" : kLuts[n.att_lut],
                   n.att_lut_frames);
}
}  // namespace

void WingletSelfTest::Epd(char* args[], int num_args) {
    DisplayEpdW21& epd = p_.epd;
    if (num_args > 0 && strcasecmp(args[0], "RESET") == 0) {
        epd.ResetTiming();
        CONSOLE_PRINTF("EPD: timing reset\r\n");
        return;
    }
    if (!epd.IsInitialized()) {
        CONSOLE_PRINTF("EPD: not initialized\r\n");
        return;
    }
    // EXPERIMENTAL tuning (t-0531), RAM only: EPD,<key>,<value>. Every change prints the tuning line below.
    if (num_args > 0) {
        DisplayEpdW21::Tuning t = epd.tuning();
        const char* key = args[0];
        const char* val = num_args > 1 ? args[1] : "";
        if (strcasecmp(key, "DEFAULTS") == 0) {
            t = DisplayEpdW21::Tuning{};
        } else if (strcasecmp(key, "PCTRL") == 0) {
            t.partial_ctrl = (uint8_t)strtoul(val, nullptr, 16);
        } else if (strcasecmp(key, "SCTRL") == 0) {
            t.settle_ctrl = (uint8_t)strtoul(val, nullptr, 16);
        } else if (strcasecmp(key, "FULL") == 0) {  // NORMAL | FAST[,temp C] | INV (t-0550)
            using FM = DisplayEpdW21::Tuning::FullMode;
            if (strcasecmp(val, "FAST") == 0 || strcmp(val, "1") == 0) {
                t.full_mode = FM::kFast;
                t.full_temp_c = (int)ArgOr(args, num_args, 2, DisplayEpdW21::kDefaultFullTempC);
            } else if (strcasecmp(val, "INV") == 0) {  // INV[,n]: every nth periodic full is the OTP full
                t.full_mode = FM::kInverse;
                t.deep_every = (int)ArgOr(args, num_args, 2, DisplayEpdW21::kDefaultDeepEvery);
            } else {
                t.full_mode = FM::kNormal;
            }
        } else if (strcasecmp(key, "AFTERFULL") == 0) {  // OFF (default) | KEEP | RESET (t-0550)
            t.full_poweroff = strcasecmp(val, "KEEP") != 0;
            t.reset_after_full = strcasecmp(val, "RESET") == 0;
        } else if (strcasecmp(key, "PWROFF") == 0) {  // 1: every partial ends with analog off (0xFF)
            t.part_poweroff = strtol(val, nullptr, 0) != 0;
        } else if (strcasecmp(key, "BORDER") == 0) {  // VCOM (default) | WHITE (full 05, partial 80) | FOLLOW | <hex>,<hex>
            if (strcasecmp(val, "WHITE") == 0) {
                t.full_border = 0x05;
                t.part_border = 0x80;
            } else if (strcasecmp(val, "FOLLOW") == 0) {
                t.full_border = t.part_border = 0x05;
            } else if (strcasecmp(val, "VCOM") == 0 || val[0] == '\0') {
                t.full_border = t.part_border = 0x80;
            } else {
                t.full_border = (uint8_t)strtoul(val, nullptr, 16);
                t.part_border = num_args > 2 ? (uint8_t)strtoul(args[2], nullptr, 16) : t.full_border;
            }
        } else if (strcasecmp(key, "FORCE") == 0) {  // one full refresh now with the current settings
            epd.ForceFull();
            CONSOLE_PRINTF("EPD: full refresh on the next push\r\n");
            return;
        } else if (strcasecmp(key, "LOG") == 0) {  // per-push log, oldest first
            // The console drops the first lines of a long answer: pad.
            for (int i = 0; i < 3; i++) CONSOLE_PRINTF("EPD: log ...\r\n");
            static const char* const kK[] = {"full", "part", "settle", "other"};
            const int n = epd.push_log_count();
            for (int i = 0; i < n; i++) {
                const DisplayEpdW21::PushRecord& r = epd.push_log(i);
                CONSOLE_PRINTF("EPD: log %2d t=%lu %-6s 22=%02X busy=%lu%s%s%s%s%s%s\r\n", i, (unsigned long)r.t_ms,
                               r.cls < 4 ? kK[r.cls] : "?", r.ctrl, (unsigned long)r.busy_ms, (r.flags & 1) ? " 26" : "",
                               (r.flags & 2) ? " temp" : "", (r.flags & 4) ? " 3C" : "", (r.flags & 8) ? " rst" : "",
                               (r.flags & 16) ? " ABORTED" : "", (r.flags & 32) ? " after-abort" : "");
                // paced: the RP2040 keeps only 10 queued ESP32 messages and drops the oldest (t-0569)
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            CONSOLE_PRINTF("EPD: log end (%d)\r\n", n);
            return;
        } else if (strcasecmp(key, "SETTLE") == 0) {
            t.settle_passes = (int)strtol(val, nullptr, 0);
        } else if (strcasecmp(key, "STYLE") == 0) {  // t-0543 A/B: FIX (default) | NEW (t-0532) | OLD (jason/winglet)
            if (strcasecmp(val, "NEW") == 0) t.style = epd::Style::kNew;
            else if (strcasecmp(val, "OLD") == 0) t.style = epd::Style::kOld;
            else t.style = epd::Style::kFix;
        } else if (strcasecmp(key, "SKIND") == 0) {  // FIX settle pass: REDRIVE (default) | HOLD
            t.settle_kind = strcasecmp(val, "HOLD") == 0 ? epd::SettleKind::kHold : epd::SettleKind::kRedrive;
        } else if (strcasecmp(key, "PERFULL") == 0) {  // content partials per full (-1 default 25, 0 never)
            t.partials_per_full = (int)strtol(val, nullptr, 0);
        } else if (strcasecmp(key, "PRESSEDGE") == 0) {  // t-0560: ON (default) | OFF (all short presses on release)
            t.key_press_edge = strcasecmp(val, "OFF") != 0 && strcmp(val, "0") != 0;
        } else if (strcasecmp(key, "QUIET") == 0) {  // ms, 0 = off
            t.quiet_ms = (int)strtol(val, nullptr, 0);
        } else if (strcasecmp(key, "SETTLEDLY") == 0) {  // ms, 0 = right after the push
            t.settle_delay_ms = (int)strtol(val, nullptr, 0);
        } else if (strcasecmp(key, "CLEANIDLE") == 0) {  // ms, 0 = any time
            t.clean_idle_ms = (int)strtol(val, nullptr, 0);
        } else if (strcasecmp(key, "PREEMPT") == 0) {  // t-0572: ON (default) | OFF (long-meaning keys on release)
            t.key_preempt = strcasecmp(val, "OFF") != 0 && strcmp(val, "0") != 0;
        } else if (strcasecmp(key, "ATT") == 0) {  // t-0572 live attitude page: ATT,<LIVE|STEADY|FORCE|KEYABORT|PERFULL|LUT>,<v>
            const char* v2 = num_args > 2 ? args[2] : "";
            const bool on = strcasecmp(v2, "ON") == 0 || strcmp(v2, "1") == 0;
            if (strcasecmp(val, "LIVE") == 0) t.att_live = on;
            else if (strcasecmp(val, "STEADY") == 0) t.att_threshold_cdeg = std::max(0, (int)strtol(v2, nullptr, 0));
            else if (strcasecmp(val, "FORCE") == 0) t.att_force = on;
            else if (strcasecmp(val, "AHEAD") == 0) t.att_ahead = on;
            else if (strcasecmp(val, "RAMP") == 0) t.att_ramp_dps = std::min(100, std::max(0, (int)strtol(v2, nullptr, 0)));
            else if (strcasecmp(val, "KEYABORT") == 0) t.att_key_abort = on;
            else if (strcasecmp(val, "PERFULL") == 0) t.att_partials_per_full = std::max(0, (int)strtol(v2, nullptr, 0));
            else if (strcasecmp(val, "LUT") == 0) {  // EXPERIMENTAL, default OTP: see epd/KEY_TIMING_AND_ATTITUDE_RATE.md
                if (strcasecmp(v2, "PLAIN") == 0) t.att_lut = (int)DisplayEpdW21::PartialLut::kPlain;
                else if (strcasecmp(v2, "REINF") == 0) t.att_lut = (int)DisplayEpdW21::PartialLut::kReinforce;
                else if (strcasecmp(v2, "FAST5") == 0) t.att_lut = (int)DisplayEpdW21::PartialLut::kFast5Hz;
                else t.att_lut = -1;
                t.att_lut_frames = (uint8_t)ArgOr(args, num_args, 3, 0);
            } else {
                CONSOLE_PRINTF("EPD: ATT,<LIVE ON|OFF | STEADY cdeg | RAMP deg/s | FORCE ON|OFF | AHEAD ON|OFF | KEYABORT ON|OFF | PERFULL n | "
                               "LUT OTP|PLAIN|REINF|FAST5[,frames]>\r\n");
                return;
            }
        } else if (strcasecmp(key, "KEYLAT") == 0) {  // OLD: every t-0560 key-latency change off (the t-0550 loop)
            if (strcasecmp(val, "OLD") == 0) {
                t.key_press_edge = false;
                t.key_preempt = false;
                t.att_live = false;
                t.quiet_ms = t.settle_delay_ms = t.clean_idle_ms = 0;
            } else {
                const DisplayEpdW21::Tuning d{};
                t.key_press_edge = d.key_press_edge;
                t.key_preempt = d.key_preempt;
                t.att_live = d.att_live;
                t.quiet_ms = d.quiet_ms;
                t.settle_delay_ms = d.settle_delay_ms;
                t.clean_idle_ms = d.clean_idle_ms;
            }
        } else if (strcasecmp(key, "ABORT") == 0) {  // EXPERIMENTAL: OFF (default) | RST | SWRST
            using AM = DisplayEpdW21::Tuning::AbortMode;
            t.abort_mode = strcasecmp(val, "RST") == 0 ? AM::kRst : strcasecmp(val, "SWRST") == 0 ? AM::kSwRst : AM::kOff;
        } else if (strcasecmp(key, "ABORTBASE") == 0) {  // TARGET (default) | PREV | ALL
            using AB = epd::RamPlan::AbortBase;
            t.abort_base = strcasecmp(val, "PREV") == 0 ? AB::kPrev : strcasecmp(val, "ALL") == 0 ? AB::kAll : AB::kTarget;
        } else if (strcasecmp(key, "ABORTFULL") == 0) {  // ON: also abort a Display Mode 1 full
            t.abort_full = strcasecmp(val, "ON") == 0 || strcmp(val, "1") == 0;
        } else if (strcasecmp(key, "ABORTKEY") == 0) {  // ON: also stomp the previous key frame
            t.abort_key = strcasecmp(val, "ON") == 0 || strcmp(val, "1") == 0;
        } else if (strcasecmp(key, "ABORTGAP") == 0) {  // ms between two aborts (min 200)
            t.abort_gap_ms = std::max(200, (int)strtol(val, nullptr, 0));
        } else if (strcasecmp(key, "ABORTRST") == 0) {  // reset pulse low ms (1..10)
            t.abort_rst_low_ms = std::min(10, std::max(1, (int)strtol(val, nullptr, 0)));
        } else if (strcasecmp(key, "LUT") == 0) {
            if (strcasecmp(val, "PLAIN") == 0) t.lut = (int)DisplayEpdW21::PartialLut::kPlain;
            else if (strcasecmp(val, "REINF") == 0) t.lut = (int)DisplayEpdW21::PartialLut::kReinforce;
            else if (strcasecmp(val, "FAST5") == 0) t.lut = (int)DisplayEpdW21::PartialLut::kFast5Hz;
            else t.lut = -1;
            t.lut_frames = (uint8_t)ArgOr(args, num_args, 2, 0);
        } else {
            CONSOLE_PRINTF("EPD: unknown '%s' (RESET DEFAULTS STYLE SKIND PERFULL FULL AFTERFULL PWROFF BORDER FORCE LOG"
                           " PCTRL SCTRL SETTLE LUT PRESSEDGE QUIET SETTLEDLY CLEANIDLE KEYLAT ABORT ABORTBASE ABORTFULL ABORTGAP"
                           " ABORTRST ABORTKEY PREEMPT ATT)\r\n", key);
            return;
        }
        epd.SetTuning(t);
        epd.ResetTiming();
        PrintEpdTuning(epd.tuning(), " (timing reset)");
        return;
    }
    using S = DisplayEpdW21::TimingStat;
    const DisplayEpdW21::Timing& t = epd.timing();
    const auto line = [](const char* name, const S& st) {
        CONSOLE_PRINTF("EPD: %-12s n=%-5lu last=%7.1f mean=%7.1f min=%7.1f max=%7.1f ms\r\n", name, (unsigned long)st.n,
                       st.last_us / 1000.0, st.mean_us() / 1000.0, st.min_us / 1000.0, st.max_us / 1000.0);
    };
    static const char* const kNames[] = {"full", "partial", "settle", "other"};
    for (int i = 0; i < (int)DisplayEpdW21::RefreshClass::kCount; i++) {
        char name[16];
        snprintf(name, sizeof(name), "busy %s", kNames[i]);
        line(name, t.busy[i]);
    }
    for (int i = 0; i < (int)DisplayEpdW21::RefreshClass::kCount; i++) {
        char name[16];
        snprintf(name, sizeof(name), "push %s", kNames[i]);
        line(name, t.push[i]);
    }
    line("draw", t.draw);
    line("poll gap", t.poll_gap);
    PrintEpdTuning(epd.tuning(), "");
    CONSOLE_PRINTF("EPD: busy = activation to first idle read (upper bound by the poll gap)\r\n");
}

void WingletSelfTest::Help() {
    // One line per print: CONSOLE_PRINTF buffers at most 512 characters.
    static const char* const kLines[] = {
        "AT+WINGLET_TEST=<test>[,args]",
        "  REV                      board revision and revision-dependent settings",
        "  I2C                      scan the ESP32 I2C bus, compare with the expected parts",
        "  BATT                     fuel gauge and charger readout",
        "  MAG[,samples]            magnetometer through its revision's bus (default 20 samples)",
        "  IMU[,samples]            accelerometer, gyroscope, temperature and SFLP quaternion at rest",
        "  AHRS[,s]                 attitude once a second for s seconds (default 10): ESP32 AHRS vs SFLP, rate, cost"
        "                           (one line per second by design; the main loop and the display pause meanwhile)",
        "  AHRS,STATS[,RESET]       fusion / FIFO / SPI-lock rates and validity since the last STATS (main loop keeps",
        "                           running: run it while the attitude page refreshes); RESET only clears",
        "  AHRS,GATE[,OLD|NEW]      unaided-turn validity rule (RAM only, default OLD; NEW = sustained one-way turn)",
        "  SD[,kb]                  card detect, mount, write/read/verify kb KB (default 1024)",
        "  BUZZER[,hz[,ms[,vol%]]]  tone (default 2700 Hz, 500 ms, volume from config)",
        "  SIREN[,ms]               siren sweep (default 3000 ms)",
        "  LIGHT[,pct[,s]]          hold the front light at pct (default 100%, 10 s)",
        "  BUTTONS[,s]              print button changes for s seconds (default 15)",
        "  EPD[,RESET]              e-paper refresh timing: BUSY time per refresh kind, push, draw, poll gap",
        "  EPD,<key>,<val>          refresh A/B + tuning, RAM only: STYLE FIX|NEW|OLD, SKIND REDRIVE|HOLD,",
        "                           SETTLE n, PERFULL n (-1 = default), FULL NORMAL|FAST[,C]|INV[,n], AFTERFULL OFF|KEEP|RESET,",
        "                           PWROFF 0|1, BORDER VCOM|WHITE|FOLLOW|<hex>[,hex], FORCE, LOG,",
        "                           PCTRL/SCTRL FC|CC|0C, LUT OTP|PLAIN|REINF|FAST5[,frames], DEFAULTS",
        "                           key latency (t-0560): PRESSEDGE ON|OFF, QUIET ms, SETTLEDLY ms, CLEANIDLE ms,",
        "                           t-0572: PREEMPT ON|OFF, ATT,LIVE|FORCE|AHEAD|KEYABORT ON|OFF, ATT,STEADY cdeg, ATT,RAMP dps, ATT,PERFULL n,",
        "                           ATT,LUT OTP|PLAIN|REINF|FAST5[,frames] (live attitude page),",
        "                           KEYLAT OLD|NEW (all four), ABORT OFF|RST|SWRST, ABORTBASE TARGET|PREV|ALL,",
        "                           ABORTFULL ON|OFF, ABORTKEY ON|OFF, ABORTGAP ms, ABORTRST ms (EXPERIMENTAL abort-on-key)",
        "  KEYLAT[,RESET]           key-to-screen latency: histogram, percentiles, causes, worst cases, aborts",
        "  KEY,<UP|DOWN|OK|BACK>[,hold ms]   inject one key press (default 120 ms; OK only on a home screen)",
        "  KEYS,<n>[,seed[,min gap ms[,max gap ms]]]  inject n random UP/DOWN presses (hold 60-200 ms); KEYS,STOP",
        "  ALL                      REV, I2C, BATT, MAG, IMU, SD (256 KB), BUZZER",
    };
    for (const char* line : kLines) {
        CONSOLE_PRINTF("%s\r\n", line);
    }
}

void WingletSelfTest::Rev() {
    const WingletBoardConfig& b = p_.board;
    CONSOLE_PRINTF("REV: part code '%s' -> %s%s\r\n", object_dictionary.device_identity.part_code,
                   WingletRevName(b.rev), b.rev_from_part_code ? "" : " (unknown revision letter, using Rev A)");
    CONSOLE_PRINTF("REV: buzzer=%s front_light=%s@%dHz sd_cd=%s mag_bus=%s battery=%umAh co_sensor=%d aht20=%d\r\n",
                   b.buzzer_drive == WingletBoardConfig::BuzzerDrive::kI2sAmplifier ? "NS4168 I2S" : "LEDC PWM",
                   b.front_light_inverted ? "FB-inverted" : "CTRL", b.front_light_pwm_hz,
                   b.sd_cd_active_low ? "active-low" : "active-high",
                   b.mag_on_imu_sensor_hub ? "IMU sensor hub" : "ESP32 I2C", b.battery_design_capacity_mah,
                   b.has_co_sensor, b.has_aht20);
}

void WingletSelfTest::I2cScan() {
    struct Expected {
        uint8_t addr;
        const char* name;
        bool rev_a;
        bool rev_b;
    };
    static const Expected kExpected[] = {
        {Ltr329::kI2cAddress, "LTR-329 light", true, true},
        {Mmc5603::kI2cAddress, "MMC5603 mag", true, false},  // Rev B: behind the IMU sensor hub.
        {Aht20::kI2cAddress, "AHT20 humidity", true, false},
        {Mp2722::kI2cAddress, "MP2722 charger", true, true},
        {Fxl6408::kI2cAddressAddrLow, "FXL6408 A", true, true},
        {Fxl6408::kI2cAddressAddrHigh, "FXL6408 B", true, true},
        {Bq27427::kI2cAddress, "BQ27427 gauge", true, true},
        {Spl06003::kI2cAddressSecondary, "SPA06 baro", true, true},
    };

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_master_get_bus_handle(WingletBSP::periph_i2c_port, &bus) != ESP_OK) {
        CONSOLE_PRINTF("I2C: FAIL bus %d not initialized\r\n", WingletBSP::periph_i2c_port);
        return;
    }
    bool found[128] = {};
    char list[160] = "";
    size_t len = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        found[addr] = i2c_master_probe(bus, addr, 20) == ESP_OK;
        if (found[addr]) len += snprintf(list + len, sizeof(list) - len, " 0x%02X", addr);
        if (len >= sizeof(list)) len = sizeof(list) - 1;
    }
    CONSOLE_PRINTF("I2C: found%s\r\n", list);

    const bool rev_b = p_.board.rev == WingletRev::kRevB;
    bool pass = true;
    for (const Expected& e : kExpected) {
        const bool expected = rev_b ? e.rev_b : e.rev_a;
        if (found[e.addr] != expected) {
            pass = false;
            CONSOLE_PRINTF("I2C:   0x%02X %s %s\r\n", e.addr, e.name,
                           expected ? "MISSING" : "present but not expected on this revision");
        }
        found[e.addr] = false;
    }
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (found[addr]) CONSOLE_PRINTF("I2C:   0x%02X unknown device (J13 connector?)\r\n", addr);
    }
    CONSOLE_PRINTF("I2C: %s\r\n", PassFail(pass));
}

void WingletSelfTest::Battery() {
    {
        // Charger register dump (REG00h-16h): input current limit, DPDM detection, VINDPM/IINDPM state.
        char line[3 * 0x17 + 1] = {};
        bool all_ok = true;
        for (uint8_t r = 0; r <= 0x16; r++) {
            uint8_t v = 0;
            all_ok &= p_.charger.ReadRegister(r, &v);
            snprintf(line + 3 * r, 4, "%02X ", v);
        }
        CONSOLE_PRINTF("BATT: MP2722 regs 00-16%s: %s\r\n", all_ok ? "" : " (read errors)", line);
    }
    Bq27427& g = p_.fuel_gauge;
    uint16_t mv = 0, temp_dk = 0, flags = 0, soc = 0, rem = 0, fcc = 0, cur_raw = 0;
    bool ok = g.ReadStandardCommand(Bq27427::kCmdVoltage, &mv) &&
              g.ReadStandardCommand(Bq27427::kCmdTemperature, &temp_dk) &&
              g.ReadStandardCommand(Bq27427::kCmdFlags, &flags) &&
              g.ReadStandardCommand(Bq27427::kCmdStateOfCharge, &soc) &&
              g.ReadStandardCommand(Bq27427::kCmdRemCapacity, &rem) &&
              g.ReadStandardCommand(Bq27427::kCmdFullChargeCap, &fcc) &&
              g.ReadStandardCommand(Bq27427::kCmdAverageCurrent, &cur_raw);
    if (!ok) {
        CONSOLE_PRINTF("BATT: FAIL fuel gauge read (initialized=%d)\r\n", g.IsInitialized());
    } else {
        CONSOLE_PRINTF(
            "BATT: gauge %umV %d.%dC SOC %u%% rem %umAh full %umAh avg %dmA flags 0x%04X (design %umAh, "
            "terminate %umV, chem %u)\r\n",
            mv, (temp_dk - 2732) / 10, abs(temp_dk - 2732) % 10, soc, rem, fcc, static_cast<int16_t>(cur_raw), flags,
            g.config().design_capacity_mah, g.config().terminate_voltage_mv, g.config().chem_profile);
    }

    Mp2722& c = p_.charger;
    const bool charger_ok = c.Update();
    CONSOLE_PRINTF("BATT: charger %s power_good=%d charging=%d status=%u thermal_reg=%d faults(chg=%d boost=%d wdt=%d)\r\n",
                   charger_ok ? "ok" : "READ FAIL", c.IsPowerGood(), c.IsCharging(),
                   static_cast<unsigned>(c.GetChargeStatus()), c.IsInThermalRegulation(), c.HasChgFault(),
                   c.HasBoostFault(), c.HasWatchdogFault());

    // Plausibility only: a cell between 3.0 and 4.45 V and a gauge configured for this board's pack.
    const bool pass = ok && charger_ok && mv >= 3000 && mv <= 4450 &&
                      g.config().design_capacity_mah == p_.board.battery_design_capacity_mah;
    CONSOLE_PRINTF("BATT: %s\r\n", PassFail(pass));
}

void WingletSelfTest::Mag(uint32_t num_samples) {
    Mmc5603& m = p_.mag;
    CONSOLE_PRINTF("MAG: bus=%s initialized=%d product_id=0x%02X\r\n",
                   m.UsesSensorHub() ? "IMU sensor hub" : "ESP32 I2C", m.IsInitialized(), m.GetProductId());
    if (!m.IsInitialized() && m.UsesSensorHub()) {
        // The boot-time init failed and its ESP_LOG output does not reach this console: show the hub state, then
        // retry the init once.
        uint8_t who = 0, ctrl1 = 0, if_cfg = 0, master = 0, st = 0;
        const bool regs_ok = p_.imu.ShubDebugRegisters(&who, &ctrl1, &if_cfg, &master, &st);
        CONSOLE_PRINTF("MAG: imu init=%d regs_ok=%d WHO_AM_I=0x%02X CTRL1=0x%02X IF_CFG=0x%02X MASTER_CONFIG=0x%02X "
                       "STATUS_MASTER=0x%02X\r\n",
                       p_.imu.IsInitialized(), regs_ok, who, ctrl1, if_cfg, master, st);
        uint8_t pid = 0, status = 0;
        const bool read_ok = p_.imu.ShubReadRegisters(Mmc5603::kI2cAddress, Mmc5603::kRegProdId, &pid, 1, &status);
        CONSOLE_PRINTF("MAG: hub read 0x%02X[0x%02X]: ok=%d value=0x%02X status=0x%02X (bit0 endop, bits3-6 NACK)\r\n",
                       Mmc5603::kI2cAddress, Mmc5603::kRegProdId, read_ok, pid, status);
        CONSOLE_PRINTF("MAG: init retry %s\r\n", m.Init() ? "ok" : "FAILED");
    }
    if (!m.IsInitialized()) {
        CONSOLE_PRINTF("MAG: FAIL not initialized\r\n");
        return;
    }
    if (num_samples == 0 || num_samples > 200) num_samples = 20;
    const uint32_t count_before = m.GetSampleCount();
    float sum = 0, sum_sq = 0, min_b = 1e9f, max_b = 0;
    glm::vec3 first{}, last{};
    uint32_t read_errors = 0;
    for (uint32_t i = 0; i < num_samples; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (!m.Update()) read_errors++;
        last = glm::vec3(m.GetMagneticFieldXUt(), m.GetMagneticFieldYUt(), m.GetMagneticFieldZUt());
        if (i == 0) first = last;
        const float b = sqrtf(last.x * last.x + last.y * last.y + last.z * last.z);
        sum += b;
        sum_sq += b * b;
        min_b = fminf(min_b, b);
        max_b = fmaxf(max_b, b);
    }
    const uint32_t new_samples = m.GetSampleCount() - count_before;
    const float mean = sum / num_samples;
    const float sd = sqrtf(fmaxf(sum_sq / num_samples - mean * mean, 0.0f));
    if (m.UsesSensorHub()) {
        const uint8_t* h = m.LastHubBytes();
        CONSOLE_PRINTF("MAG: hub raw Xout0..Zout2: %02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n", h[0], h[1], h[2],
                       h[3], h[4], h[5], h[6], h[7], h[8]);
    }
    CONSOLE_PRINTF("MAG: first (%.1f, %.1f, %.1f) last (%.1f, %.1f, %.1f) uT\r\n", first.x, first.y, first.z, last.x,
                   last.y, last.z);
    CONSOLE_PRINTF("MAG: |B| mean %.1f sd %.2f min %.1f max %.1f uT, %lu decoded samples, %lu read errors\r\n", mean,
                   sd, min_b, max_b, new_samples, read_errors);
    // Earth's field is 25-65 uT; allow for nearby magnets and an uncalibrated offset. A pinned axis (raw 0 or
    // full scale, +-3200 uT) means the read is broken. At rest the readings should change by noise only.
    const bool pinned = fabsf(last.x) >= 3199.0f || fabsf(last.y) >= 3199.0f || fabsf(last.z) >= 3199.0f;
    const bool pass = read_errors == 0 && new_samples > 0 && mean > 10.0f && mean < 200.0f && !pinned &&
                      sd < 5.0f && first != last;
    CONSOLE_PRINTF("MAG: %s%s%s\r\n", PassFail(pass), first == last ? " (readings frozen)" : "",
                   pinned ? " (axis pinned at full scale)" : "");
}

void WingletSelfTest::Imu(uint32_t num_samples) {
    Lsm6dsv& imu = p_.imu;
    if (!imu.IsInitialized()) {
        CONSOLE_PRINTF("IMU: FAIL not initialized\r\n");
        return;
    }
    if (num_samples == 0 || num_samples > 200) num_samples = 20;
    float a_sum = 0, a_sq = 0, g_max = 0, t_sum = 0;
    uint32_t read_errors = 0, quat_valid = 0, quat_changes = 0;
    glm::quat last_q = imu.GetQuaternion();
    for (uint32_t i = 0; i < num_samples; i++) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (!imu.Update()) {
            read_errors++;
            continue;
        }
        const float a = glm::length(imu.GetAccelMg());
        a_sum += a;
        a_sq += a * a;
        g_max = fmaxf(g_max, glm::length(imu.GetGyroMdps()));
        t_sum += imu.GetTemperatureC();
        if (imu.IsQuaternionValid()) quat_valid++;
        const glm::quat q = imu.GetQuaternion();
        if (q != last_q) quat_changes++;
        last_q = q;
    }
    const uint32_t n = num_samples - read_errors;
    const float a_mean = n ? a_sum / n : 0, a_sd = n ? sqrtf(fmaxf(a_sq / n - a_mean * a_mean, 0)) : 0;
    const float t_mean = n ? t_sum / n : 0;
    const glm::quat q = imu.GetQuaternion();
    CONSOLE_PRINTF("IMU: |a| mean %.0f mg sd %.1f mg, |gyro| max %.0f mdps, temp %.1f C, %lu read errors\r\n", a_mean,
                   a_sd, g_max, t_mean, read_errors);
    CONSOLE_PRINTF("IMU: quaternion valid %lu/%lu, %lu updates seen, last (%.3f, %.3f, %.3f, %.3f) |q| %.3f\r\n",
                   quat_valid, n, quat_changes, q.w, q.x, q.y, q.z, glm::length(q));
    // At rest: gravity only (1 g within 10%), gyro below 5 dps, quaternion running and unit length.
    const bool pass = read_errors == 0 && a_mean > 900 && a_mean < 1100 && g_max < 5000 && t_mean > -20 &&
                      t_mean < 80 && quat_valid == n && quat_changes > 0 && fabsf(glm::length(q) - 1.0f) < 0.01f;
    CONSOLE_PRINTF("IMU: %s\r\n", PassFail(pass));
}

void WingletSelfTest::AhrsStats(bool reset_only) {
    // t-0579: counters since the last call (then cleared), read without stopping the main loop, so the rates are the
    // ones of the running UI (e.g. the attitude page refreshing back to back).
    SensorFusion& f = p_.fusion;
    const SensorFusion::AhrsStatus& st = f.GetAhrsStatus();
    const Lsm6dsv::FifoStats& fs = p_.imu.GetFifoStats();
    WingletSpiBus::UserStats bus[WingletSpiBus::kNumUsers];
    const bool have_bus = WingletSpiBus::GetStats(bus);
    if (!reset_only) {
        const double t = (esp_timer_get_time() - st.stats_t0_us) * 1e-6;
        const double ts = t > 0.001 ? t : 0.001;
        const uint32_t samples = st.samples - st.stats_samples0;
        CONSOLE_PRINTF("AHRS STATS: %.1f s | FIFO %.1f samples/s (nominal %.2f Hz), fusion Update %.1f/s, with samples "
                       "%.1f/s, max gap %.1f ms, max batch %lu, overruns %lu | FIFO reads %lu, lock fails %lu, level "
                       "max %lu last %lu words\r\n",
                       t, samples / ts, st.sample_rate_hz, st.updates / ts, st.updates_with_samples / ts,
                       st.gap_max_us / 1000.0, (unsigned long)st.batch_max, (unsigned long)st.fifo_overruns,
                       (unsigned long)fs.reads, (unsigned long)fs.bus_fails, (unsigned long)fs.level_max,
                       (unsigned long)fs.level_last);
        if (have_bus) {
            static const char* const kName[WingletSpiBus::kNumUsers] = {"IMU", "EPD"};
            for (int i = 0; i < WingletSpiBus::kNumUsers; i++) {
                const WingletSpiBus::UserStats& b = bus[i];
                CONSOLE_PRINTF("AHRS STATS: SPI lock %s: %lu locks (%.1f/s), %lu waited (max %.2f ms, mean %.3f ms), "
                               "%lu timeouts, held max %.2f ms mean %.3f ms\r\n",
                               kName[i], (unsigned long)b.locks, b.locks / ts, (unsigned long)b.waits,
                               b.wait_max_us / 1000.0, b.waits ? b.wait_sum_us / 1000.0 / b.waits : 0.0,
                               (unsigned long)b.timeouts, b.hold_max_us / 1000.0,
                               b.locks ? b.hold_sum_us / 1000.0 / b.locks : 0.0);
            }
        }
        static const char* const kWhy[3] = {"-", "turning without GNSS", "acceleration recovery"};
        CONSOLE_PRINTF("AHRS STATS: %s, attitude %s%s%s (%.1f s left) | not valid %.1f s: no AHRS %.1f, turn %.1f (%lu "
                       "arms), recovery %.1f (%lu arms) | turn lpf %.2f dps (limit %.1f), one-way heading %.1f deg (%s gate), "
                       "GNSS %s, rest %d, acc err %.1f%s%s | R %.1f P %.1f\r\n",
                       st.active ? "ESP32 AHRS" : "SFLP fallback", f.IsAttitudeValid() ? "valid" : "NOT VALID",
                       st.invalid_reason ? ": " : "", st.invalid_reason ? kWhy[st.invalid_reason % 3] : "",
                       st.invalid_left_s, (st.invalid_ms[0] + st.invalid_ms[1] + st.invalid_ms[2]) / 1000.0,
                       st.invalid_ms[0] / 1000.0, st.invalid_ms[1] / 1000.0, (unsigned long)st.invalid_arms[1],
                       st.invalid_ms[2] / 1000.0, (unsigned long)st.invalid_arms[2], st.turn_lpf_dps,
                       f.config().unaided_turn_dps, st.turn_heading_deg, f.NewTurnGate() ? "NEW" : "OLD",
                       st.gnss_valid ? "on" : "off", st.at_rest, st.accel_error_deg,
                       st.accel_ignored ? " (ignored)" : "", st.accel_recovery ? " RECOVERY" : "", f.GetRollDeg(),
                       f.GetPitchDeg());
    }
    f.ResetRateStats();
    p_.imu.ResetFifoStats();
    WingletSpiBus::ResetStats();
    if (reset_only) CONSOLE_PRINTF("AHRS STATS: reset\r\n");
}

void WingletSelfTest::Ahrs(uint32_t duration_s) {
    // Read-only: keeps the fusion running (the main loop is blocked while a test runs) and prints its state.
    SensorFusion& f = p_.fusion;
    if (duration_s == 0 || duration_s > 3600) duration_s = 10;
    const SensorFusion::AhrsStatus& st = f.GetAhrsStatus();
    CONSOLE_PRINTF("AHRS: FIFO %.2f Hz, %s\r\n", st.sample_rate_hz, st.active ? "ESP32 AHRS active" : "SFLP fallback");
    uint32_t last_samples = st.samples, min_rate = UINT32_MAX, max_rate = 0, inactive_s = 0;
    float max_cost_us = 0, max_up_drift_deg = 0, max_sflp_diff_deg = 0;
    const glm::vec3 up0 = st.up_sensor;
    for (uint32_t s = 1; s <= duration_s; s++) {
        float cost_sum_us = 0;
        uint32_t calls = 0;
        const int64_t until = NowUs() + 1000000;
        while (NowUs() < until) {
            f.Update();
            cost_sum_us += st.update_us;
            max_cost_us = fmaxf(max_cost_us, st.update_us);
            calls++;
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        const uint32_t rate = st.samples - last_samples;
        last_samples = st.samples;
        min_rate = rate < min_rate ? rate : min_rate;
        max_rate = rate > max_rate ? rate : max_rate;
        if (!st.active) inactive_s++;
        const float up_drift_deg = acosf(fminf(1.f, glm::dot(up0, st.up_sensor))) * 57.29578f;
        max_up_drift_deg = fmaxf(max_up_drift_deg, up_drift_deg);
        max_sflp_diff_deg = fmaxf(max_sflp_diff_deg, st.sflp_tilt_diff_deg);
        CONSOLE_PRINTF(
            "AHRS: t=%lus %s %lu sps ovr=%lu cost %.0f us/call | R %.2f P %.2f H %.1f | SFLP R %.2f P %.2f | "
            "up (%.3f %.3f %.3f) drift %.2f vs SFLP %.2f deg | acc err %.1f%s | gyro bias %.3f %.3f %.3f dps | "
            "GNSS %s %.1f m/s | attitude %s | stack free %u B\r\n"
            "AHRS:   rest %d bias %s (%lu saves) in-flight bias %.3f %.3f %.3f dps | wind %s %.1f %.1f m/s, TAS %.1f m/s | "
            "dV err %.1f deg | slip %.1f turn %.1f dps G %.2f\r\n",
            s, st.active ? "AHRS" : "SFLP", rate, st.fifo_overruns, calls ? cost_sum_us / calls : 0.f, f.GetRollDeg(),
            f.GetPitchDeg(), f.GetHeadingDeg(), f.GetSflpRollDeg(), f.GetSflpPitchDeg(), st.up_sensor.x,
            st.up_sensor.y, st.up_sensor.z, up_drift_deg, st.sflp_tilt_diff_deg, st.accel_error_deg,
            st.accel_ignored ? " (ignored)" : "", st.gyro_bias_dps.x, st.gyro_bias_dps.y, st.gyro_bias_dps.z,
            st.gnss_valid ? "on" : "off", st.ground_speed_mps, st.attitude_valid ? "valid" : "INVALID",
            static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)), st.at_rest,
            st.gyro_bias_confirmed ? "confirmed" : "provisional", st.gyro_bias_saves, st.omega_i_dps.x,
            st.omega_i_dps.y, st.omega_i_dps.z, st.wind_valid ? "valid" : "none", st.wind_n_mps, st.wind_e_mps,
            st.airspeed_mps, st.gnss_dv_error_deg, f.GetSlipSkidDeg(), f.GetTurnRateDps(), f.GetGLoad());
    }
    // At rest: AHRS active and at its rate, no FIFO overruns, tilt steady (the "up" vector, not Euler angles,
    // which are ill-defined near +-90 deg pitch, e.g. a board lying flat) and within 2 deg of the SFLP's.
    const float expected = st.sample_rate_hz;
    const bool pass = inactive_s == 0 && st.fifo_overruns == 0 && min_rate > 0.9f * expected &&
                      max_rate < 1.1f * expected && max_up_drift_deg < 0.3f && max_sflp_diff_deg < 2.f;
    CONSOLE_PRINTF("AHRS: %lu-%lu sps, max cost %.0f us, tilt drift max %.2f deg, vs SFLP max %.2f deg, %lu s on SFLP\r\n",
                   min_rate, max_rate, max_cost_us, max_up_drift_deg, max_sflp_diff_deg, inactive_s);
    CONSOLE_PRINTF("AHRS: %s\r\n", PassFail(pass));
}

void WingletSelfTest::Sd(uint32_t size_kb) {
    SdCard& sd = p_.sd;
    bool level = false;
    const bool level_ok = sd.ReadCardDetectLevel(&level);
    CONSOLE_PRINTF("SD: detect line %s (active-%s) -> %s, mounted=%d\r\n",
                   level_ok ? (level ? "HIGH" : "LOW") : "READ FAIL", p_.board.sd_cd_active_low ? "low" : "high",
                   sd.IsCardPresent() ? "card present" : "no card", sd.IsMounted());
    if (!sd.IsMounted()) {
        CONSOLE_PRINTF("SD: FAIL no mounted card (insert a FAT-formatted card; remove it and run again to check the "
                       "detect line flips)\r\n");
        return;
    }
    sdmmc_card_t* card = sd.card();
    const uint64_t mb = (static_cast<uint64_t>(card->csd.capacity) * card->csd.sector_size) / (1024 * 1024);
    CONSOLE_PRINTF("SD: card '%s' %llu MB, bus %d kHz, 1-bit\r\n", card->cid.name, static_cast<unsigned long long>(mb),
                   card->real_freq_khz);

    if (size_kb == 0 || size_kb > 16384) size_kb = 1024;
    char path[48];
    snprintf(path, sizeof(path), "%s/wtest.bin", sd.mount_point());
    // Test buffer in PSRAM for the duration of the test (no static RAM on boards that never run it).
    static constexpr size_t kBlockLen = 4096;
    uint8_t* block = static_cast<uint8_t*>(heap_caps_malloc(kBlockLen, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (block == nullptr) {
        CONSOLE_PRINTF("SD: FAIL no memory for the test buffer\r\n");
        return;
    }

    FILE* f = fopen(path, "wb");
    if (f == nullptr) {
        CONSOLE_PRINTF("SD: FAIL open %s for write\r\n", path);
        heap_caps_free(block);
        return;
    }
    const uint32_t num_blocks = size_kb / 4 ? size_kb / 4 : 1;
    int64_t t0 = NowUs();
    bool write_ok = true;
    for (uint32_t i = 0; i < num_blocks && write_ok; i++) {
        for (size_t j = 0; j < kBlockLen; j++) block[j] = static_cast<uint8_t>(i * 31 + j);
        write_ok = fwrite(block, 1, kBlockLen, f) == kBlockLen;
    }
    write_ok = (fclose(f) == 0) && write_ok;
    const int64_t write_us = NowUs() - t0;

    f = fopen(path, "rb");
    bool read_ok = f != nullptr;
    t0 = NowUs();
    for (uint32_t i = 0; i < num_blocks && read_ok; i++) {
        read_ok = fread(block, 1, kBlockLen, f) == kBlockLen;
        for (size_t j = 0; j < kBlockLen && read_ok; j++) read_ok = block[j] == static_cast<uint8_t>(i * 31 + j);
    }
    if (f != nullptr) fclose(f);
    heap_caps_free(block);
    const int64_t read_us = NowUs() - t0;
    remove(path);

    const float kb = num_blocks * 4.0f;
    CONSOLE_PRINTF("SD: write %.0f KB %s %.0f KB/s, read+verify %s %.0f KB/s\r\n", kb, write_ok ? "ok" : "FAILED",
                   kb * 1e6f / (write_us ? write_us : 1), read_ok ? "ok" : "FAILED",
                   kb * 1e6f / (read_us ? read_us : 1));
    CONSOLE_PRINTF("SD: %s\r\n", PassFail(write_ok && read_ok));
}

void WingletSelfTest::Beep(uint32_t freq_hz, uint32_t duration_ms, uint32_t volume_pct) {
    Buzzer& bz = p_.buzzer;
    if (!bz.IsInitialized()) {
        CONSOLE_PRINTF("BUZZER: FAIL not initialized\r\n");
        return;
    }
    if (freq_hz < 100 || freq_hz > 7000) freq_hz = 2700;
    bz.PlayTone(freq_hz, duration_ms, static_cast<uint8_t>(volume_pct > 100 ? 100 : volume_pct));
    const bool update_ok = bz.Update();
    const bool amp = bz.drive() == Buzzer::Drive::kI2sAmplifier;
    CONSOLE_PRINTF("BUZZER: %lu Hz for %lu ms via %s%s; listen for the tone\r\n", freq_hz, duration_ms,
                   amp ? "NS4168 amplifier" : "LEDC PWM", amp ? (bz.IsAmplifierEnabled() ? ", CTRL high" : ", CTRL LOW")
                                                             : "");
    CONSOLE_PRINTF("BUZZER: %s (drive started; tone is a listening check)\r\n",
                   PassFail(update_ok && (!amp || bz.IsAmplifierEnabled())));
}

void WingletSelfTest::Siren(uint32_t duration_ms) {
    p_.buzzer.SetSiren(true);
    siren_until_us_ = NowUs() + static_cast<int64_t>(duration_ms) * 1000;
    CONSOLE_PRINTF("SIREN: on for %lu ms\r\n", duration_ms);
}

void WingletSelfTest::Light(uint32_t level_pct, uint32_t duration_s) {
    if (level_pct > 100) level_pct = 100;
    p_.epd.SetFrontLight(level_pct / 100.0f);
    light_until_us_ = NowUs() + static_cast<int64_t>(duration_s) * 1000000;
    CONSOLE_PRINTF("LIGHT: front light %lu%% for %lu s (%s)\r\n", level_pct, duration_s,
                   p_.board.front_light_inverted ? "Rev B: 0% is very dim, not off" : "Rev A: 0% is off");
}

void WingletSelfTest::Buttons(uint32_t duration_s) {
    buttons_until_us_ = NowUs() + static_cast<int64_t>(duration_s) * 1000000;
    button0_presses_ = 0;
    if (!p_.gpio_b.ReadInputs(&last_button_bits_)) last_button_bits_ = 0xFF;
    CONSOLE_PRINTF("BUTTONS: watching for %lu s, bits 0x%02X (active low; bit0=SW7/B4 Enter/Back, bit1=Down, "
                   "bit2=OK, bit3=Up)\r\n",
                   duration_s, last_button_bits_ & 0x0F);
}

void WingletSelfTest::Update(uint8_t button_bits) {
    const int64_t now = NowUs();
    if (siren_until_us_ != 0 && now >= siren_until_us_) {
        siren_until_us_ = 0;
        p_.buzzer.SetSiren(false);
        CONSOLE_PRINTF("SIREN: off\r\n");
    }
    if (light_until_us_ != 0 && now >= light_until_us_) {
        light_until_us_ = 0;
        CONSOLE_PRINTF("LIGHT: back to auto-brightness\r\n");
    }
    if (buttons_until_us_ != 0) {
        const uint8_t changed = (button_bits ^ last_button_bits_) & 0x0F;
        if (changed) {
            if ((changed & 0x01) && !(button_bits & 0x01)) button0_presses_++;
            CONSOLE_PRINTF("BUTTONS: 0x%02X\r\n", button_bits & 0x0F);
            last_button_bits_ = button_bits;
        }
        if (now >= buttons_until_us_) {
            buttons_until_us_ = 0;
            CONSOLE_PRINTF("BUTTONS: done, %lu SW7/B4 presses seen\r\n", button0_presses_);
        }
    }
}
