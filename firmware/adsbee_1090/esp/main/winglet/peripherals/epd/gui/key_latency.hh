#ifndef KEY_LATENCY_HH_
#define KEY_LATENCY_HH_

#include <cstdint>
#include <cstdio>
#include <cstring>

// Key-to-screen latency instrument (t-0560), pure (host tested in gui/tools/test_key_latency.cpp).
//
// Per key event that leads to a frame: contact = the first raw sample of the press (ButtonDebouncer::contact_ms),
// event = the debounced event the UI acted on (press edge, release = short press, or long press), draw = the last
// draw of the key frame before it was pushed, push = the key frame's push (the visible change starts right after
// it), done = the panel idle again after that push (the change complete). cause = what the panel was doing when the
// event fired: why the push had to wait. AT+WINGLET_TEST=KEYLAT prints a histogram of contact -> push, percentiles,
// a split by cause and the worst cases.
// t-0572: each record also carries its screen transition (from = the screen when the key fired, to = the screen pushed),
// split per transition + key + fire (e.g. "traffic->status OK press"); the draw time per screen; and the live attitude
// page's rate (frames pushed, frame period = fps, sample-to-push age, how many were steady 1 Hz frames).
namespace winglet_ui {

enum class PanelState : uint8_t { kIdle, kContent, kSettle, kKey, kClean, kFull, kOther, kCount };
inline const char* PanelStateName(PanelState s) {
    static const char* const k[] = {"idle", "content", "settle", "key", "clean", "full", "other"};
    return (int)s < (int)PanelState::kCount ? k[(int)s] : "?";
}
// t-0580: why a loop pass on the live attitude page started no push (epd_loop.hh NoPush, same order).
inline const char* NoPushReasonName(int r) {
    static const char* const k[] = {"busy",     "busy+ahead", "busy-wait", "followup", "steady",
                                    "steady1s", "rest",       "invalid",   "same",     "other"};
    return r >= 0 && r < 10 ? k[r] : "?";
}
enum class KeyFire : uint8_t { kPressEdge, kRelease, kLong };
inline const char* KeyFireName(KeyFire f) { return f == KeyFire::kPressEdge ? "press" : f == KeyFire::kRelease ? "release" : "long"; }
// Debouncer bit k: 0 Back, 1 Down, 2 OK, 3 Up.
inline const char* KeyBitName(int k) {
    static const char* const n[] = {"BACK", "DOWN", "OK", "UP"};
    return k >= 0 && k < 4 ? n[k] : "?";
}

class KeyLatency {
   public:
    static constexpr int kBuckets = 10;
    static constexpr uint32_t kEdges[kBuckets - 1] = {50, 100, 150, 200, 300, 400, 600, 1000, 2000};
    static constexpr int kRing = 256;
    static constexpr int kWorst = 8;
    static constexpr int kMaxOpen = 4;

    struct Rec {
        uint32_t contact = 0, event = 0, draw = 0, push = 0, done = 0;
        uint8_t key = 0;
        KeyFire fire = KeyFire::kPressEdge;
        PanelState cause = PanelState::kIdle;
        bool aborted = false;  // the key frame stomped on the running update (EXPERIMENTAL ABORT)
        uint8_t from = 0xFF, to = 0xFF;  // screen ids (t-0572), 0xFF unknown
        uint32_t total() const { return push - contact; }
    };

    static int Bucket(uint32_t ms) {
        int b = 0;
        while (b < kBuckets - 1 && ms >= kEdges[b]) b++;
        return b;
    }

    // A key event the UI acted on; panel = what the panel is doing right now.
    void OnEvent(int key, KeyFire fire, uint32_t contact_ms, uint32_t now_ms, PanelState panel, int from_screen = -1) {
        if (n_open_ == kMaxOpen) {  // more events than one frame can carry before it is pushed: keep the newest
            memmove(open_, open_ + 1, sizeof(Rec) * (kMaxOpen - 1));
            n_open_--;
            coalesced_++;
        }
        Rec& r = open_[n_open_++];
        r = Rec{};
        r.key = (uint8_t)key;
        r.fire = fire;
        r.contact = (now_ms - contact_ms < 60000) ? contact_ms : now_ms;  // a long press: contact is the hold start
        r.event = now_ms;
        r.cause = panel;
        r.from = from_screen < 0 ? 0xFF : (uint8_t)from_screen;
    }
    bool open() const { return n_open_ > 0; }
    // The key frame was drawn (again: draw-ahead redraws on later events).
    void OnDraw(uint32_t now_ms) {
        for (int i = 0; i < n_open_; i++) r(i).draw = now_ms;
    }
    // The key frame was pushed (aborted: after stomping on a running update).
    void OnPush(uint32_t now_ms, bool aborted, int to_screen = -1) {
        if (n_open_ == 0) return;
        FinishBatch(kNoDone);
        for (int i = 0; i < n_open_; i++) {
            Rec& x = open_[i];
            if (x.draw == 0) x.draw = now_ms;
            x.push = now_ms;
            x.aborted = aborted;
            x.to = to_screen < 0 ? 0xFF : (uint8_t)to_screen;
            batch_[i] = x;
        }
        n_batch_ = n_open_;
        n_open_ = 0;
    }
    // The panel went idle: the pushed key frame is complete.
    void OnIdle(uint32_t now_ms) { FinishBatch(now_ms); }

    void Reset() {
        auto sink = sink_;
        void* ctx = sink_ctx_;
        auto name = screen_name_;
        *this = KeyLatency();
        sink_ = sink;
        sink_ctx_ = ctx;
        screen_name_ = name;
    }
    // Draw time of one frame of screen (us), t-0572.
    void OnDrawTime(int screen, uint32_t us) {
        if (screen < 0 || screen >= kScreens) return;
        DrawStat& d = draw_[screen];
        d.n++;
        d.sum_us += us;
        if (us > d.max_us) d.max_us = us;
    }
    // Live attitude page (t-0572): a live frame was pushed at now_ms showing the sample taken at sample_ms; steady =
    // it was the 1 Hz fallback (the attitude had not moved). A gap over kLiveGapMs starts a new run (not a period).
    // pitch / roll: the attitude drawn in the pushed frame (t-0577): a frame whose attitude differs from the previous
    // pushed one by >= 0.05 deg counts as a distinct attitude.
    void OnLivePush(uint32_t now_ms, uint32_t sample_ms, bool steady, double pitch = 0, double roll = 0) {
        LiveStat& l = live_;
        if (!l.n || pitch - l.last_pitch >= 0.05 || l.last_pitch - pitch >= 0.05 || roll - l.last_roll >= 0.05 ||
            l.last_roll - roll >= 0.05)
            l.distinct++;
        l.last_pitch = pitch;
        l.last_roll = roll;
        if (l.n && now_ms - l.last_ms <= kLiveGapMs) {
            const uint32_t p = now_ms - l.last_ms;
            l.periods++;
            l.period_sum += p;
            if (p > l.period_max) l.period_max = p;
            if (!l.period_min || p < l.period_min) l.period_min = p;
        }
        const uint32_t age = now_ms - sample_ms;
        l.n++;
        l.age_sum += age;
        if (age > l.age_max) l.age_max = age;
        if (steady) l.steady++;
        l.last_ms = now_ms;
    }
    // The live page's state each loop pass while it is shown (t-0577): moving (the attitude moved within the steady
    // interval) or steady; the gaps between calls (capped at 1 s) add to that state's time.
    void OnLiveState(uint32_t now_ms, bool moving) {
        LiveStat& l = live_;
        if (l.state_ms) {
            const uint32_t dt = now_ms - l.state_ms;
            if (dt <= 1000) (moving ? l.moving_ms : l.steady_ms) += dt;
        }
        l.state_ms = now_ms;
    }
    // A new attitude sample reached the UI loop (the fused attitude changed its sample time), t-0577.
    void OnSourceSample() { live_.source_samples++; }
    // t-0580: each loop pass on the live attitude page: why = the NoPush reason (epd_loop.hh) when it started no
    // push, -1 when it did. KEYLAT prints the counts, so one printout names what holds the page back.
    static constexpr int kNoPushReasons = 10;
    void OnNoPush(int why) {
        if (why < 0) live_.push_passes++;
        else if (why < kNoPushReasons) live_.no_push[why]++;
    }
    // t-0589: where key presses came from. press: a debounced press edge (bit k), injected: those the KEY / KEYS
    // injector was holding; glitch: contacts rejected by the debouncer; read_fail: a key read that failed (no key).
    void OnKeySource(uint8_t press, uint8_t injected, uint8_t glitch, bool read_fail) {
        for (int k = 0; k < 4; k++) {
            const uint8_t m = (uint8_t)(1u << k);
            if (press & m) ((injected & m) ? src_.injected : src_.real)++;
            if (glitch & m) src_.glitches++;
        }
        if (read_fail) src_.read_fails++;
    }
    void OnInjectorStoppedByKey() { src_.stopped_by_key++; }
    struct SourceStat {
        uint32_t real = 0, injected = 0, glitches = 0, read_fails = 0, stopped_by_key = 0;
    };
    const SourceStat& source() const { return src_; }
    void SetFifoSamples(uint32_t hz) { live_.fifo_samples = hz; }  // the AHRS FIFO sample rate, Hz (printed as is)
    struct LiveStat {
        uint32_t n = 0, steady = 0, periods = 0, period_sum = 0, period_min = 0, period_max = 0, age_sum = 0, age_max = 0,
                 last_ms = 0;
        uint32_t distinct = 0, moving_ms = 0, steady_ms = 0, state_ms = 0, source_samples = 0, fifo_samples = 0;
        double last_pitch = 0, last_roll = 0;
        uint32_t push_passes = 0, no_push[10] = {};  // t-0580 (kNoPushReasons)
        uint32_t page_ms() const { return moving_ms + steady_ms; }
        // distinct attitudes on the glass per second x 100, over the time the page was shown
        uint32_t distinct_x100() const { return page_ms() ? (uint32_t)(100000ull * distinct / page_ms()) : 0; }
        // frames per second x 100 over the measured periods (0: none)
        uint32_t fps_x100() const { return periods ? (uint32_t)(100000ull * periods / period_sum) : 0; }
    };
    const LiveStat& live() const { return live_; }
    static constexpr uint32_t kLiveGapMs = 3000;
    static constexpr int kScreens = 16;
    static constexpr int kTrans = 24;
    struct Trans {
        uint8_t from = 0xFF, to = 0xFF, key = 0;
        KeyFire fire = KeyFire::kPressEdge;
        uint32_t n = 0, sum = 0, max = 0;
    };
    int num_trans() const { return n_trans_; }
    const Trans& trans(int i) const { return trans_[i]; }
    // Screen names for Print (t-0572); null: numbers.
    void set_screen_name(const char* (*name)(int)) { screen_name_ = name; }

    // Optional: called with every finished record (host simulator; unused on the device).
    void set_sink(void (*sink)(void*, const Rec&), void* ctx) { sink_ = sink; sink_ctx_ = ctx; }

    // print(line): one line per call, no line end.
    template <typename F>
    void Print(F print) const {
        char b[200];
        snprintf(b, sizeof b, "KEYLAT: n=%lu (press-edge %lu, release %lu, long %lu), aborted %lu, coalesced %lu",
                 (unsigned long)n_, (unsigned long)n_fire_[0], (unsigned long)n_fire_[1], (unsigned long)n_fire_[2],
                 (unsigned long)n_aborted_, (unsigned long)coalesced_);
        print(b);
        snprintf(b, sizeof b,
                 "KEYLAT: key presses real %lu injected %lu; glitches rejected %lu; key reads failed %lu; injector "
                 "stopped by a real key %lu",
                 (unsigned long)src_.real, (unsigned long)src_.injected, (unsigned long)src_.glitches,
                 (unsigned long)src_.read_fails, (unsigned long)src_.stopped_by_key);
        print(b);
        if (n_ == 0) return;
        snprintf(b, sizeof b, "KEYLAT: contact->push ms (last %d): p50=%lu p90=%lu p99=%lu max=%lu; contact->done max=%lu",
                 RingCount(), (unsigned long)Pct(50), (unsigned long)Pct(90), (unsigned long)Pct(99),
                 (unsigned long)max_total_, (unsigned long)max_done_);
        print(b);
        int o = snprintf(b, sizeof b, "KEYLAT: hist");
        for (int i = 0; i < kBuckets; i++) {
            if (i == 0) o += snprintf(b + o, sizeof b - o, " <%lu:%lu", (unsigned long)kEdges[0], (unsigned long)hist_[i]);
            else if (i == kBuckets - 1) o += snprintf(b + o, sizeof b - o, " >=%lu:%lu", (unsigned long)kEdges[i - 1], (unsigned long)hist_[i]);
            else o += snprintf(b + o, sizeof b - o, " %lu-%lu:%lu", (unsigned long)kEdges[i - 1], (unsigned long)kEdges[i], (unsigned long)hist_[i]);
        }
        print(b);
        o = snprintf(b, sizeof b, "KEYLAT: by cause (n/mean/max ms):");
        for (int c = 0; c < (int)PanelState::kCount; c++) {
            if (!cause_n_[c]) continue;
            o += snprintf(b + o, sizeof b - o, " %s %lu/%lu/%lu", PanelStateName((PanelState)c), (unsigned long)cause_n_[c],
                          (unsigned long)(cause_sum_[c] / cause_n_[c]), (unsigned long)cause_max_[c]);
        }
        print(b);
        o = snprintf(b, sizeof b, "KEYLAT: by fire (n/mean/max ms):");
        for (int f = 0; f < 3; f++) {
            if (!n_fire_[f]) continue;
            o += snprintf(b + o, sizeof b - o, " %s %lu/%lu/%lu", KeyFireName((KeyFire)f), (unsigned long)n_fire_[f],
                          (unsigned long)(fire_sum_[f] / n_fire_[f]), (unsigned long)fire_max_[f]);
        }
        print(b);
        // t-0572: per transition (from->to key fire: n/mean/max ms contact -> push), up to 3 per line
        for (int i = 0; i < n_trans_; i += 3) {
            o = snprintf(b, sizeof b, "KEYLAT: by transition:");
            for (int j = i; j < n_trans_ && j < i + 3; j++) {
                const Trans& x = trans_[j];
                o += snprintf(b + o, sizeof b - o, " %s->%s %s %s %lu/%lu/%lu;", Name(x.from), Name(x.to), KeyBitName(x.key),
                              KeyFireName(x.fire), (unsigned long)x.n, (unsigned long)(x.sum / x.n), (unsigned long)x.max);
            }
            print(b);
        }
        for (int i = 0; i < n_worst_; i++) {
            const Rec& x = worst_[i];
            snprintf(b, sizeof b,
                     "KEYLAT: worst %d: t=%lu.%03lu s %s %s %s->%s hold=%lu wait=%lu (draw at +%lu) total=%lu done=%lu cause=%s%s", i + 1,
                     (unsigned long)(x.contact / 1000), (unsigned long)(x.contact % 1000), KeyBitName(x.key),
                     KeyFireName(x.fire), Name(x.from), Name(x.to), (unsigned long)(x.event - x.contact), (unsigned long)(x.push - x.event),
                     (unsigned long)(x.draw - x.event), (unsigned long)x.total(),
                     (unsigned long)(x.done ? x.done - x.contact : 0), PanelStateName(x.cause), x.aborted ? " (aborted it)" : "");
            print(b);
        }
    }
    // Draw time per screen and the live attitude rate (t-0572); printed even with no key records.
    template <typename F>
    void PrintScreens(F print) const {
        char b[200];
        int o = snprintf(b, sizeof b, "KEYLAT: draw ms per screen (n/mean/max):");
        int k = 0;
        for (int s = 0; s < kScreens; s++) {
            if (!draw_[s].n) continue;
            if (k && k % 5 == 0) {
                print(b);
                o = snprintf(b, sizeof b, "KEYLAT: draw ms per screen (cont):");
            }
            k++;
            o += snprintf(b + o, sizeof b - o, " %s %lu/%lu.%lu/%lu.%lu", Name((uint8_t)s), (unsigned long)draw_[s].n,
                          (unsigned long)(draw_[s].sum_us / draw_[s].n / 1000), (unsigned long)(draw_[s].sum_us / draw_[s].n / 100 % 10),
                          (unsigned long)(draw_[s].max_us / 1000), (unsigned long)(draw_[s].max_us / 100 % 10));
        }
        print(b);
        const LiveStat& l = live_;
        const uint32_t f = l.fps_x100();
        snprintf(b, sizeof b,
                 "KEYLAT: attitude live frames=%lu (steady 1 Hz %lu) fps=%lu.%02lu period ms min/mean/max=%lu/%lu/%lu "
                 "sample->push ms mean/max=%lu/%lu",
                 (unsigned long)l.n, (unsigned long)l.steady, (unsigned long)(f / 100), (unsigned long)(f % 100),
                 (unsigned long)l.period_min, (unsigned long)(l.periods ? l.period_sum / l.periods : 0),
                 (unsigned long)l.period_max, (unsigned long)(l.n ? l.age_sum / l.n : 0), (unsigned long)l.age_max);
        print(b);
        const uint32_t d = l.distinct_x100(), pm = l.page_ms();
        snprintf(b, sizeof b,
                 "KEYLAT: attitude distinct=%lu (%lu.%02lu/s over %lu.%01lu s shown: moving %lu.%01lu s, steady %lu.%01lu s); "
                 "source %lu new samples/s seen by the UI loop, AHRS FIFO %lu Hz",
                 (unsigned long)l.distinct, (unsigned long)(d / 100), (unsigned long)(d % 100), (unsigned long)(pm / 1000),
                 (unsigned long)(pm / 100 % 10), (unsigned long)(l.moving_ms / 1000), (unsigned long)(l.moving_ms / 100 % 10),
                 (unsigned long)(l.steady_ms / 1000), (unsigned long)(l.steady_ms / 100 % 10),
                 (unsigned long)(pm ? 1000ull * l.source_samples / pm : 0), (unsigned long)l.fifo_samples);
        print(b);
        // t-0580: loop passes on the live page, with a push started / without and why (epd_loop.hh NoPush)
        o = snprintf(b, sizeof b, "KEYLAT: attitude passes push=%lu, no push:", (unsigned long)l.push_passes);
        for (int i = 0; i < kNoPushReasons && o < (int)sizeof b; i++)
            o += snprintf(b + o, sizeof b - o, " %s %lu", NoPushReasonName(i), (unsigned long)l.no_push[i]);
        print(b);
    }

    uint32_t count() const { return n_; }
    uint32_t hist(int b) const { return hist_[b]; }
    uint32_t max_total() const { return max_total_; }
    uint32_t Pct(int p) const {
        const int n = RingCount();
        if (n == 0) return 0;
        uint16_t v[kRing];
        memcpy(v, ring_, sizeof(uint16_t) * n);
        for (int i = 1; i < n; i++)  // insertion sort: n <= 256, printed on request only
            for (int j = i; j > 0 && v[j - 1] > v[j]; j--) { uint16_t t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
        int idx = (p * n + 99) / 100 - 1;
        if (idx < 0) idx = 0;
        if (idx >= n) idx = n - 1;
        return v[idx];
    }
    const Rec& worst(int i) const { return worst_[i]; }
    int num_worst() const { return n_worst_; }

   private:
    static constexpr uint32_t kNoDone = 0;
    struct DrawStat { uint32_t n = 0, max_us = 0; uint64_t sum_us = 0; };
    const char* Name(uint8_t s) const {
        if (s == 0xFF) return "?";
        if (screen_name_) return screen_name_(s);
        static const char* const kNum[kScreens] = {"0", "1", "2",  "3",  "4",  "5",  "6",  "7",
                                                   "8", "9", "10", "11", "12", "13", "14", "15"};  // const: flash
        return s < kScreens ? kNum[s] : "?";
    }
    void AddTrans(const Rec& x, uint32_t t) {
        int i = 0;
        while (i < n_trans_ && !(trans_[i].from == x.from && trans_[i].to == x.to && trans_[i].key == x.key &&
                                 trans_[i].fire == x.fire))
            i++;
        if (i == n_trans_) {
            if (n_trans_ == kTrans) return;  // table full: counted in the totals only
            Trans& n = trans_[n_trans_++];
            n.from = x.from;
            n.to = x.to;
            n.key = x.key;
            n.fire = x.fire;
        }
        Trans& r = trans_[i];
        r.n++;
        r.sum += t;
        if (t > r.max) r.max = t;
    }
    Rec& r(int i) { return open_[i]; }
    int RingCount() const { return n_ < (uint32_t)kRing ? (int)n_ : kRing; }

    void FinishBatch(uint32_t done_ms) {
        for (int i = 0; i < n_batch_; i++) {
            Rec x = batch_[i];
            x.done = done_ms;
            Record(x);
        }
        n_batch_ = 0;
    }
    void Record(const Rec& x) {
        if (sink_) sink_(sink_ctx_, x);
        const uint32_t t = x.total();
        hist_[Bucket(t)]++;
        ring_[n_ % kRing] = (uint16_t)(t > 65535 ? 65535 : t);
        n_++;
        if (t > max_total_) max_total_ = t;
        if (x.done && x.done - x.contact > max_done_) max_done_ = x.done - x.contact;
        const int c = (int)x.cause, f = (int)x.fire;
        cause_n_[c]++;
        cause_sum_[c] += t;
        if (t > cause_max_[c]) cause_max_[c] = t;
        n_fire_[f]++;
        fire_sum_[f] += t;
        if (t > fire_max_[f]) fire_max_[f] = t;
        if (x.aborted) n_aborted_++;
        AddTrans(x, t);
        // worst list, longest first
        int pos = n_worst_;
        while (pos > 0 && worst_[pos - 1].total() < t) pos--;
        if (pos >= kWorst) return;
        const int last = n_worst_ < kWorst ? n_worst_ : kWorst - 1;
        for (int i = last; i > pos; i--) worst_[i] = worst_[i - 1];
        worst_[pos] = x;
        if (n_worst_ < kWorst) n_worst_++;
    }

    Rec open_[kMaxOpen];
    int n_open_ = 0;
    Rec batch_[kMaxOpen];
    int n_batch_ = 0;
    uint32_t n_ = 0, coalesced_ = 0, n_aborted_ = 0;
    uint32_t hist_[kBuckets] = {};
    uint16_t ring_[kRing] = {};
    uint32_t max_total_ = 0, max_done_ = 0;
    uint32_t cause_n_[(int)PanelState::kCount] = {}, cause_sum_[(int)PanelState::kCount] = {},
             cause_max_[(int)PanelState::kCount] = {};
    uint32_t n_fire_[3] = {}, fire_sum_[3] = {}, fire_max_[3] = {};
    Rec worst_[kWorst];
    int n_worst_ = 0;
    void (*sink_)(void*, const Rec&) = nullptr;
    void* sink_ctx_ = nullptr;
    Trans trans_[kTrans];
    int n_trans_ = 0;
    DrawStat draw_[kScreens];
    LiveStat live_;
    SourceStat src_;
    const char* (*screen_name_)(int) = nullptr;
};

}  // namespace winglet_ui

#endif  // KEY_LATENCY_HH_
