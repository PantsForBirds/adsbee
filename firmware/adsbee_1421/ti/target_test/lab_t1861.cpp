// BENCH ONLY (t-1861): AT+LRX, compiled in with -DLAB_T1861. Never part of a release build.
// Pokes at the LR2021 while it receives, to study the MODE_S signal level above the fixed-gain ceiling:
//   AT+LRX=R,<addr_hex>,<num_words>                 read registers / RAM
//   AT+LRX=W,<addr_hex>,<value_hex>[,<mask_hex>]    write a word (masked if a mask is given)
//   AT+LRX=S,<addr_hex>,<num_words>,<samples>       sample a block: AND / OR of every word over the samples
//   AT+LRX=F,<addr_hex>,<shift>,<width>,<samples>   sample one field: min, p10, p50, p90, p99, max
//   AT+LRX=G,<step>                                 SetAgcGainManual while receiving (no receiver restart)
//   AT+LRX=P                                        GetOokPacketStatus of the last packet
//   AT+LRX=C,<0|1>                                  1 = report levels without the MODE_S ceiling (lab default)
//   AT+LRX=T,<low_step>,<period_us>,<low_us>[,<high_step>]   alternate the gain from the main loop; T,0 stops;
//                                                   low_step 14 = AGC (gain 0) in the slice, needs F30150 bit 6
//   AT+LRX?                                         state of C and T
#ifdef LAB_T1861
#include "lab_t1861.hh"

#include "adsbee.hh"
#include "comms.hh"
#include "hal.hh"
#include "lr2021/lr2021_rssi_levels.hh"

namespace {
struct GainAlternation {
    uint8_t low_step = 0;
    uint8_t high_step = 13;
    uint32_t period_us = 0;  // 0 = off.
    uint32_t low_us = 0;
    uint64_t start_us = 0;
    bool low = false;
    uint32_t switches = 0;
    uint32_t failures = 0;
    uint32_t max_switch_us = 0;
};
GainAlternation alternation;
uint16_t histogram[1024];
}  // namespace

void LabT1861Update() {
    if (alternation.period_us == 0) return;
    const uint64_t now_us = get_time_since_boot_us();
    const bool want_low = ((now_us - alternation.start_us) % alternation.period_us) < alternation.low_us;
    if (want_low == alternation.low) return;
    if (!adsbee.lr2021.SetAgcGainManual(want_low ? alternation.low_step : alternation.high_step)) {
        alternation.failures++;
    }
    const uint32_t took_us = static_cast<uint32_t>(get_time_since_boot_us() - now_us);
    if (took_us > alternation.max_switch_us) alternation.max_switch_us = took_us;
    alternation.low = want_low;
    alternation.switches++;
}

CPP_AT_CALLBACK(ATLabT1861Callback) {
    if (!adsbee.LR2021IsEnabled()) {
        CPP_AT_ERROR("LR2021 interface disabled.");
    }
    if (op == '?') {
        CPP_AT_PRINTF("+LRX=no_ceiling=%u,alt_low=%u,alt_high=%u,alt_period_us=%lu,alt_low_us=%lu,switches=%lu,"
                      "failures=%lu,max_switch_us=%lu\r\n",
                      LR2021RssiLevels::lab_no_ceiling ? 1 : 0, alternation.low_step, alternation.high_step,
                      (unsigned long)alternation.period_us, (unsigned long)alternation.low_us,
                      (unsigned long)alternation.switches, (unsigned long)alternation.failures,
                      (unsigned long)alternation.max_switch_us);
        CPP_AT_SILENT_SUCCESS();
    }
    if (op != '=' || !CPP_AT_HAS_ARG(0) || args[0].size() != 1) {
        CPP_AT_ERROR("AT+LRX=<R|W|S|F|G|P|C|T>,...");
    }
    const char sub = args[0][0];
    uint32_t words[LR2021::kMaxBlockWords];
    switch (sub) {
        case 'R': {
            uint32_t addr, num_words;
            if (num_args < 3) CPP_AT_ERROR("R,<addr_hex>,<num_words>");
            CPP_AT_TRY_ARG2NUM_BASE(1, addr, 16);
            CPP_AT_TRY_ARG2NUM(2, num_words);
            if (num_words < 1 || num_words > 16) CPP_AT_ERROR("1..16 words.");
            if (!adsbee.lr2021.ReadRegMem32(addr, words, num_words)) CPP_AT_ERROR("Read failed.");
            CPP_AT_PRINTF("+LRX=R,%06lX", (unsigned long)addr);
            for (uint32_t i = 0; i < num_words; i++) CPP_AT_PRINTF(",%08lX", (unsigned long)words[i]);
            CPP_AT_PRINTF("\r\n");
            CPP_AT_SILENT_SUCCESS();
        }
        case 'W': {
            uint32_t addr, value, mask = 0xFFFFFFFF;
            if (num_args < 3) CPP_AT_ERROR("W,<addr_hex>,<value_hex>[,<mask_hex>]");
            CPP_AT_TRY_ARG2NUM_BASE(1, addr, 16);
            CPP_AT_TRY_ARG2NUM_BASE(2, value, 16);
            if (num_args > 3) CPP_AT_TRY_ARG2NUM_BASE(3, mask, 16);
            const bool ok = (num_args > 3) ? adsbee.lr2021.WriteRegMemMask32(addr, mask, value)
                                           : adsbee.lr2021.WriteRegMem32(addr, &value, 1);
            if (!ok) CPP_AT_ERROR("Write failed.");
            CPP_AT_SUCCESS();
        }
        case 'S': {
            uint32_t addr, num_words, samples;
            if (num_args < 4) CPP_AT_ERROR("S,<addr_hex>,<num_words>,<samples>");
            CPP_AT_TRY_ARG2NUM_BASE(1, addr, 16);
            CPP_AT_TRY_ARG2NUM(2, num_words);
            CPP_AT_TRY_ARG2NUM(3, samples);
            if (num_words < 1 || num_words > 16 || samples < 1 || samples > 100000) CPP_AT_ERROR("Out of range.");
            uint32_t all_and[16], all_or[16];
            for (uint32_t i = 0; i < 16; i++) {
                all_and[i] = 0xFFFFFFFF;
                all_or[i] = 0;
            }
            const uint64_t start_us = get_time_since_boot_us();
            for (uint32_t s = 0; s < samples; s++) {
                if ((s & 0xFF) == 0) adsbee.FeedWatchdog();
                if (!adsbee.lr2021.ReadRegMem32(addr, words, num_words)) CPP_AT_ERROR("Read failed.");
                for (uint32_t i = 0; i < num_words; i++) {
                    all_and[i] &= words[i];
                    all_or[i] |= words[i];
                }
            }
            CPP_AT_PRINTF("+LRX=S,%06lX,us=%lu", (unsigned long)addr,
                          (unsigned long)(get_time_since_boot_us() - start_us));
            for (uint32_t i = 0; i < num_words; i++) {
                CPP_AT_PRINTF(",%08lX/%08lX", (unsigned long)all_and[i], (unsigned long)all_or[i]);
            }
            CPP_AT_PRINTF("\r\n");
            CPP_AT_SILENT_SUCCESS();
        }
        case 'F': {
            uint32_t addr, shift, width, samples;
            if (num_args < 5) CPP_AT_ERROR("F,<addr_hex>,<shift>,<width>,<samples>");
            CPP_AT_TRY_ARG2NUM_BASE(1, addr, 16);
            CPP_AT_TRY_ARG2NUM(2, shift);
            CPP_AT_TRY_ARG2NUM(3, width);
            CPP_AT_TRY_ARG2NUM(4, samples);
            if (shift > 31 || width < 1 || width > 10 || samples < 1 || samples > 60000) {
                CPP_AT_ERROR("Out of range.");
            }
            const uint32_t num_bins = 1u << width;
            for (uint32_t i = 0; i < num_bins; i++) histogram[i] = 0;
            const uint64_t start_us = get_time_since_boot_us();
            for (uint32_t s = 0; s < samples; s++) {
                if ((s & 0xFF) == 0) adsbee.FeedWatchdog();
                if (!adsbee.lr2021.ReadRegMem32(addr, words, 1)) CPP_AT_ERROR("Read failed.");
                histogram[(words[0] >> shift) & (num_bins - 1)]++;
            }
            const uint32_t took_us = static_cast<uint32_t>(get_time_since_boot_us() - start_us);
            // Percentiles: lowest value v with count(<= v) >= share.
            const uint32_t shares_pm[] = {0, 100, 500, 900, 990, 1000};
            uint32_t result[6] = {};
            uint32_t seen = 0, k = 0;
            for (uint32_t v = 0; v < num_bins && k < 6; v++) {
                seen += histogram[v];
                while (k < 6 && seen > 0 && seen * 1000ull >= static_cast<uint64_t>(shares_pm[k]) * samples) {
                    result[k++] = v;
                }
            }
            CPP_AT_PRINTF("+LRX=F,%06lX,us=%lu,min=%lu,p10=%lu,p50=%lu,p90=%lu,p99=%lu,max=%lu\r\n",
                          (unsigned long)addr, (unsigned long)took_us, (unsigned long)result[0],
                          (unsigned long)result[1], (unsigned long)result[2], (unsigned long)result[3],
                          (unsigned long)result[4], (unsigned long)result[5]);
            CPP_AT_SILENT_SUCCESS();
        }
        case 'G': {
            uint32_t step;
            if (num_args < 2) CPP_AT_ERROR("G,<step>");
            CPP_AT_TRY_ARG2NUM(1, step);
            if (step > 13) CPP_AT_ERROR("Step 0..13.");
            if (!adsbee.lr2021.SetAgcGainManual(static_cast<uint8_t>(step))) CPP_AT_ERROR("SetAgcGainManual failed.");
            CPP_AT_SUCCESS();
        }
        case 'P': {
            LR2021::OokPacketStatus status = {};
            if (!adsbee.lr2021.GetOokPacketStatus(&status)) CPP_AT_ERROR("GetOokPacketStatus failed.");
            CPP_AT_PRINTF("+LRX=P,len=%u,rssi_avg=%u,rssi_high=%u,lqi=%u\r\n", status.pkt_len, status.rssi_avg,
                          status.rssi_high, status.lqi);
            CPP_AT_SILENT_SUCCESS();
        }
        case 'C': {
            uint32_t on;
            if (num_args < 2) CPP_AT_ERROR("C,<0|1>");
            CPP_AT_TRY_ARG2NUM(1, on);
            LR2021RssiLevels::lab_no_ceiling = on != 0;
            CPP_AT_SUCCESS();
        }
        case 'T': {
            uint32_t low_step, period_us = 0, low_us = 0, high_step = 13;
            if (num_args < 2) CPP_AT_ERROR("T,<low_step>,<period_us>,<low_us>[,<high_step>] or T,0");
            CPP_AT_TRY_ARG2NUM(1, low_step);
            if (low_step != 0) {
                if (num_args < 4) CPP_AT_ERROR("T,<low_step>,<period_us>,<low_us>[,<high_step>]");
                CPP_AT_TRY_ARG2NUM(2, period_us);
                CPP_AT_TRY_ARG2NUM(3, low_us);
                if (num_args > 4) CPP_AT_TRY_ARG2NUM(4, high_step);
                if (low_step > 14 || high_step < 1 || high_step > 13 || period_us < 200 || low_us >= period_us) {
                    CPP_AT_ERROR("Out of range.");
                }
            }
            const uint8_t restore_step = alternation.high_step;
            const bool was_on = alternation.period_us != 0;
            alternation = GainAlternation();
            if (low_step == 0) {
                if (was_on && !adsbee.lr2021.SetAgcGainManual(restore_step)) CPP_AT_ERROR("Restore failed.");
                CPP_AT_SUCCESS();
            }
            alternation.low_step = static_cast<uint8_t>(low_step == 14 ? 0 : low_step);  // 14: AGC in the slice.
            alternation.high_step = static_cast<uint8_t>(high_step);
            alternation.low_us = low_us;
            alternation.start_us = get_time_since_boot_us();
            alternation.period_us = period_us;
            CPP_AT_SUCCESS();
        }
        default:
            break;
    }
    CPP_AT_ERROR("AT+LRX=<R|W|S|F|G|P|C|T>,...");
}
#endif  // LAB_T1861
