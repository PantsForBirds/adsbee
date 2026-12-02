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
namespace winglet_ui {

enum class PanelState : uint8_t { kIdle, kContent, kSettle, kKey, kClean, kFull, kOther, kCount };
inline const char* PanelStateName(PanelState s) {
    static const char* const k[] = {"idle", "content", "settle", "key", "clean", "full", "other"};
    return (int)s < (int)PanelState::kCount ? k[(int)s] : "?";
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
        uint32_t total() const { return push - contact; }
    };

    static int Bucket(uint32_t ms) {
        int b = 0;
        while (b < kBuckets - 1 && ms >= kEdges[b]) b++;
        return b;
    }

    // A key event the UI acted on; panel = what the panel is doing right now.
    void OnEvent(int key, KeyFire fire, uint32_t contact_ms, uint32_t now_ms, PanelState panel) {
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
    }
    bool open() const { return n_open_ > 0; }
    // The key frame was drawn (again: draw-ahead redraws on later events).
    void OnDraw(uint32_t now_ms) {
        for (int i = 0; i < n_open_; i++) r(i).draw = now_ms;
    }
    // The key frame was pushed (aborted: after stomping on a running update).
    void OnPush(uint32_t now_ms, bool aborted) {
        if (n_open_ == 0) return;
        FinishBatch(kNoDone);
        for (int i = 0; i < n_open_; i++) {
            Rec& x = open_[i];
            if (x.draw == 0) x.draw = now_ms;
            x.push = now_ms;
            x.aborted = aborted;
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
        *this = KeyLatency();
        sink_ = sink;
        sink_ctx_ = ctx;
    }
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
        for (int i = 0; i < n_worst_; i++) {
            const Rec& x = worst_[i];
            snprintf(b, sizeof b,
                     "KEYLAT: worst %d: t=%lu.%03lu s %s %s hold=%lu wait=%lu (draw at +%lu) total=%lu done=%lu cause=%s%s", i + 1,
                     (unsigned long)(x.contact / 1000), (unsigned long)(x.contact % 1000), KeyBitName(x.key),
                     KeyFireName(x.fire), (unsigned long)(x.event - x.contact), (unsigned long)(x.push - x.event),
                     (unsigned long)(x.draw - x.event), (unsigned long)x.total(),
                     (unsigned long)(x.done ? x.done - x.contact : 0), PanelStateName(x.cause), x.aborted ? " (aborted it)" : "");
            print(b);
        }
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
};

}  // namespace winglet_ui

#endif  // KEY_LATENCY_HH_
