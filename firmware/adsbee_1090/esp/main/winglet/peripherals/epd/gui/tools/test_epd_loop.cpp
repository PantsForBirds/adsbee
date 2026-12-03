// Host app-loop model of the WingletApp e-paper path (t-0580): the REAL Shell (keys, navigation, drawing into a real
// canvas, so the dirty check hashes real pixels), the REAL RefreshPolicy / LiveAttitude / KeyLatency and the REAL push
// step (epd_loop.hh, the code WingletApp::Update runs). Faked: the clock, the panel (BUSY 363 ms per partial, 1758 ms
// per full), draw times (per screen, board 2), the 200 ms UiFrame rebuild and the AHRS (attitude input, validity and
// the rest detector modelled on SensorFusion's: low-passed gyro under 2 deg/s per axis for 1.5 s).
// Route as on the device: home (traffic) -> Back = menu -> OK = Backup attitude, by debounced key presses.
// From gui/ (see tools/run_host_tests.sh for the full command line).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "epd_loop.hh"
#include "ui_shell.hh"

using namespace winglet_ui;

static int g_fail = 0;
static bool g_verbose = false;
#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fail++;                                              \
        }                                                          \
    } while (0)

struct Att {
    double pitch = 0, roll = 0, heading = 0;
    bool valid = true;
};
using AttFn = std::function<Att(double t)>;

struct Model {
    // ---- configuration
    AttFn att;
    bool ramp = false;  // the RAMP test input: at_rest forced false, valid forced true (as WingletApp)
    bool force = false;
    int threshold_cdeg = LiveAttitude::kDefaultThresholdCdeg;
    uint32_t loop_ms = 4;  // one loop pass without drawing (fusion 225-230 /s)
    // ---- state
    UiWork* work = new UiWork();
    Shell* sh = new Shell(*work, nullptr);
    Canvas c{176, 264, kRotate270, kWhite};
    UiFrame fr;
    RefreshPolicy pol;
    KeyLatency kl;
    EpdLoop loop;
    ButtonDebouncer keys;
    uint32_t now = 0, busy_until = 0, frame_ms = 0;
    bool have_frame = false;
    // rest detector
    double lp_p = 0, lp_r = 0, lp_h = 0, rest_rp = 0, rest_rr = 0, rest_rh = 0, prev_p = 0, prev_r = 0, prev_h = 0,
           rest_s = 0;
    bool at_rest = false, rest_init = false;
    double ahrs_t = -1;
    uint64_t fused_us = 0;
    // results
    struct Push { uint32_t t; int screen; RefreshKind kind; double pitch, roll; };
    std::vector<Push> pushes;
    RefreshKind last_kind = RefreshKind::kNone;
    int pushes_on_att = 0;
    uint32_t att_passes = 0;
    std::vector<std::pair<uint32_t, uint8_t>> key_script;  // (time, debouncer bit) presses of 120 ms

    Model() {
        fr.seq = 1;
        fr.t_unix = 1700000000;
        fr.ownship.valid = true;
        fr.ownship.gs_kts = 105;
        fr.ownship.baro_alt_ft = 4520;
        fr.ownship.track_deg = 94;
        pol.set_partials_per_full(RefreshPolicy::kPartialsPerFull);
        pol.set_settle_passes(RefreshPolicy::kSettlePasses);
        pol.set_quiet_ms(1500);
        pol.set_settle_delay_ms(1200);
        pol.set_clean_idle_ms(30000);
        pol.set_live_partials_per_full(150);
        kl.set_screen_name([](int s) { return ScreenName((ScreenId)s); });
    }
    // The fusion, every loop pass: 120 Hz samples since the last pass.
    void Fusion() {
        const double t = now / 1000.0;
        while (ahrs_t < 0 || ahrs_t + 1.0 / 120 <= t) {
            ahrs_t = ahrs_t < 0 ? t : ahrs_t + 1.0 / 120;
            const Att a = att(ahrs_t);
            if (!rest_init) { prev_p = a.pitch; prev_r = a.roll; prev_h = a.heading; rest_init = true; }
            const double dt = 1.0 / 120;
            const double gp = (a.pitch - prev_p) / dt, gr = (a.roll - prev_r) / dt, gh = (a.heading - prev_h) / dt;
            prev_p = a.pitch; prev_r = a.roll; prev_h = a.heading;
            const double al = 1 - std::exp(-2 * 3.14159265 * 2 * dt), rl = 1 - std::exp(-dt / 0.5);  // 2 Hz, 0.5 s
            lp_p += al * (gp - lp_p); lp_r += al * (gr - lp_r); lp_h += al * (gh - lp_h);
            rest_rp += rl * (lp_p - rest_rp); rest_rr += rl * (lp_r - rest_rr); rest_rh += rl * (lp_h - rest_rh);
            const double dev = std::sqrt((lp_p - rest_rp) * (lp_p - rest_rp) + (lp_r - rest_rr) * (lp_r - rest_rr) +
                                         (lp_h - rest_rh) * (lp_h - rest_rh));
            const bool still = dev < 2 && std::fabs(rest_rp) < 2 && std::fabs(rest_rr) < 2 && std::fabs(rest_rh) < 2;
            rest_s = still ? rest_s + dt : 0;
            at_rest = rest_s >= 1.5;
            fused_us = (uint64_t)(ahrs_t * 1e6);
        }
    }
    void FillAhrs() {
        const Att a = att(ahrs_t < 0 ? 0 : ahrs_t);
        fr.ahrs.valid = ramp ? true : a.valid;
        fr.ahrs.pitch_deg = a.pitch;
        fr.ahrs.roll_deg = a.roll;
        fr.ahrs.heading_deg = a.heading;
        fr.ahrs.invalid_reason = a.valid ? 0 : 2;
        fr.ahrs.invalid_left_s = a.valid ? 0 : 5;
    }
    static uint32_t DrawMs(int s) {
        return s == (int)ScreenId::kAtt ? 50 : s == (int)ScreenId::kTraffic ? 30 : s == (int)ScreenId::kMenu ? 17 : 18;
    }
    // ---- EpdLoop host
    uint32_t Draw(uint32_t* us) {
        sh->Render(c, fr);
        const uint32_t ms = DrawMs(Screen());
        now += ms;  // the draw takes loop time
        *us = ms * 1000;
        return RefreshPolicy::HashFrame(c.data(), c.byte_size());
    }
    int Screen() const { return (int)sh->Current(); }
    bool WarningUp() const { return sh->WarningUp(); }
    void RefreshAhrs() { if (have_frame) FillAhrs(); }
    double Pitch() const { return fr.ahrs.pitch_deg; }
    double Roll() const { return fr.ahrs.roll_deg; }
    bool Valid() const { return fr.ahrs.valid; }
    int Tag() const {
        const auto& a = fr.ahrs;
        return AttTag(a.valid, a.invalid_reason, a.invalid_left_s, a.pitch_deg, a.roll_deg);
    }
    uint32_t SampleMs(uint32_t n) const { return ramp ? n : (uint32_t)(fused_us / 1000); }
    uint64_t FusedSampleUs() const { return fused_us; }
    bool FollowUpPending() const { return false; }
    void PushFollowUp() {}
    void Start(RefreshKind k, uint32_t ms) {
        busy_until = now + ms;
        pushes.push_back({now, Screen(), k, fr.ahrs.pitch_deg, fr.ahrs.roll_deg});
    }
    void PushFull() { Start(RefreshKind::kFull, 1758); }
    void PushPartial() { Start(RefreshKind::kPartial, 363); }
    void PushSettle() { Start(RefreshKind::kSettle, 363); }
    bool AbortForKey(bool) { busy_until = now + 9; return true; }
    uint32_t TypicalPartialMs() const { return 363; }
    uint32_t PushNowMs() const { return now; }
    void StageDraw() {}
    void StagePush() {}

    // One WingletApp::Update pass (the parts that matter for the e-paper).
    void Pass() {
        Fusion();
        // keys
        uint8_t bits = 0xFF;
        for (auto& k : key_script)
            if (now >= k.first && now < k.first + 120) bits &= (uint8_t)~(1u << k.second);
        keys.Update(bits, now);
        const bool ev = sh->OnKeys(keys, true, nullptr, true);
        if (ev) pol.NoteInput();
        pol.NoteKeys(keys.raw_down(), ev, now);
        // UI frame rebuild every 200 ms (ScreenManager::Update)
        if (!have_frame || now - frame_ms >= 200) {
            frame_ms = now;
            FillAhrs();
            fr.seq++;
            have_frame = true;
            sh->Update(fr);
            if (sh->TakeUrgent()) pol.NoteUrgent();
        }
        const bool busy = now < busy_until;
        const bool on_att = Screen() == (int)ScreenId::kAtt;
        const bool att_live = on_att;
        pol.set_live(att_live ? (int)ScreenId::kAtt : -1);
        pol.set_live_force(force);
        loop.live_att.threshold_cdeg = force ? 0 : threshold_cdeg;
        EpdLoopTuning tu;
        tu.att_live = att_live;
        loop.Step(*this, pol, kl, tu, now, busy, on_att);
        if (on_att) att_passes++;
        now += loop_ms;
    }
    void RunUntil(uint32_t t) { while (now < t) Pass(); }
};

// ---- inputs -----------------------------------------------------------------------------------------------------
static double Noise(double t, double amp) {  // deterministic sensor / hand-tremor noise, ~amp deg
    return amp * (0.6 * std::sin(t * 61.3) + 0.3 * std::sin(t * 23.7 + 1) + 0.1 * std::sin(t * 131.9 + 2));
}
static double Tri(double t, double rate) {
    const double ph = std::fmod(t * rate, 40.0);
    return ph < 20 ? ph - 10 : 30 - ph;
}
// A hand: tilts at 2..10 deg/s for 1..3 s, pauses 0.5..2 s, yaw wobble, tremor; held upright (P -2, R -0.6).
static Att Hand(double t) {
    static std::vector<double> seg_t, seg_rp, seg_rr;  // segment start, pitch rate, roll rate
    if (seg_t.empty()) {
        uint32_t s = 12345;
        auto rnd = [&]() { s = s * 1664525u + 1013904223u; return (s >> 8) / 16777216.0; };
        double tt = 0;
        while (tt < 400) {
            const double move = 1 + 2 * rnd(), pause = 0.5 + 1.5 * rnd();
            const double rate = (2 + 8 * rnd()) * (rnd() < 0.5 ? -1 : 1);
            seg_t.push_back(tt); seg_rp.push_back(rate); seg_rr.push_back(rate * (rnd() - 0.5) * 1.5);
            tt += move;
            seg_t.push_back(tt); seg_rp.push_back(0); seg_rr.push_back(0);
            tt += pause;
        }
    }
    // integrate the piecewise rates, bounded to +-15 deg by reflecting
    double p = -2, r = -0.6;
    for (size_t i = 0; i + 1 < seg_t.size() && seg_t[i] < t; i++) {
        const double d = std::min(t, seg_t[i + 1]) - seg_t[i];
        p += seg_rp[i] * d * (p > 13 && seg_rp[i] > 0 ? -1 : p < -15 && seg_rp[i] < 0 ? -1 : 1);
        r += seg_rr[i] * d;
        if (r > 15) r = 15;
        if (r < -15) r = -15;
    }
    Att a;
    a.pitch = p + Noise(t, 0.08);
    a.roll = r + Noise(t + 7, 0.08);
    a.heading = 90 + 3 * std::sin(t * 0.7) + Noise(t + 3, 0.2);
    return a;
}
// A slower hand (under the fusion rest detector's 2 deg/s): tilts at rmin..rmax deg/s for 2..5 s, pauses 0.5..2 s,
// tremor, a little yaw wobble.
struct SlowHand {
    std::vector<double> seg_t, seg_rp, seg_rr;
    SlowHand(uint32_t s, double rmin, double rmax) {
        auto rnd = [&]() { s = s * 1664525u + 1013904223u; return (s >> 8) / 16777216.0; };
        double tt = 0;
        while (tt < 400) {
            const double move = 2 + 3 * rnd(), pause = 0.5 + 1.5 * rnd();
            const double rate = (rmin + (rmax - rmin) * rnd()) * (rnd() < 0.5 ? -1 : 1);
            seg_t.push_back(tt); seg_rp.push_back(rate); seg_rr.push_back(rate * (rnd() - 0.5));
            tt += move;
            seg_t.push_back(tt); seg_rp.push_back(0); seg_rr.push_back(0);
            tt += pause;
        }
    }
    Att operator()(double t) const {
        double p = -2, r = -0.6;
        for (size_t i = 0; i + 1 < seg_t.size() && seg_t[i] < t; i++) {
            const double d = std::min(t, seg_t[i + 1]) - seg_t[i];
            p += seg_rp[i] * d * ((p > 8 && seg_rp[i] > 0) || (p < -12 && seg_rp[i] < 0) ? -1 : 1);
            r += seg_rr[i] * d;
        }
        Att a;
        a.pitch = p + Noise(t, 0.05);
        a.roll = r + Noise(t + 7, 0.05);
        a.heading = 90 + 1.5 * std::sin(t * 0.7) + Noise(t + 3, 0.1);
        return a;
    }
};
static Att Still(double t) {
    Att a;
    a.pitch = -2 + Noise(t, 0.03);
    a.roll = -0.6 + Noise(t + 5, 0.03);
    a.heading = 90 + Noise(t + 9, 0.05);
    return a;
}
static Att Wander(double t) {  // a unit on a desk: noise and a slow +-0.12 deg drift (temperature, bias)
    Att a;
    a.pitch = -2 + 0.12 * std::sin(t * 0.3) + Noise(t, 0.02);
    a.roll = -0.6 + 0.12 * std::cos(t * 0.21) + Noise(t + 5, 0.02);
    a.heading = 90 + Noise(t + 9, 0.05);
    return a;
}
static Att Ramp(double t) {
    Att a;
    a.pitch = Tri(t, 5);
    a.roll = 2 * a.pitch;
    return a;
}

struct Result {
    double secs = 0, pushes_s = 0, distinct_s = 0, moving_secs = 0, moving_distinct_s = 0;
    int pushes = 0, distinct = 0;
    uint32_t no_push[KeyLatency::kNoPushReasons] = {}, push_passes = 0, live_frames = 0, att_passes = 0;
    uint32_t counted() const {
        uint32_t n = push_passes;
        for (uint32_t v : no_push) n += v;
        return n;
    }
};
static Result Run(AttFn f, bool ramp, uint32_t t_meas, uint32_t t_end, bool verbose_print = false) {
    Model m;
    m.att = f;
    m.ramp = ramp;
    m.key_script = {{2000, 0}, {4000, 2}};  // Back (menu), OK (Backup attitude: the first row)
    m.RunUntil(t_meas);
    CHECK(m.Screen() == (int)ScreenId::kAtt);
    m.kl.Reset();
    m.att_passes = 0;
    const size_t p0 = m.pushes.size();
    m.RunUntil(t_end);
    Result r;
    // time the input moves (pitch or roll faster than 0.5 deg/s over the surrounding 0.5 s, so tremor / noise of
    // <= 0.1 deg does not count), 50 ms steps, and the distinct pushes in that time
    std::vector<bool> mv((t_end - t_meas) / 50 + 1);
    for (uint32_t t = t_meas; t < t_end; t += 50) {
        const Att a = f((t - 250) / 1000.0), b = f((t + 250) / 1000.0);
        const bool moving = std::fabs(b.pitch - a.pitch) >= 0.25 || std::fabs(b.roll - a.roll) >= 0.25;
        mv[(t - t_meas) / 50] = moving;
        if (moving) r.moving_secs += 0.05;
    }
    int moving_distinct = 0;
    r.secs = (t_end - t_meas) / 1000.0;
    double lp = 1e9, lr = 1e9;
    for (size_t i = p0; i < m.pushes.size(); i++) {
        const auto& p = m.pushes[i];
        if (p.kind == RefreshKind::kSettle) continue;
        r.pushes++;
        if (std::fabs(p.pitch - lp) >= 0.05 || std::fabs(p.roll - lr) >= 0.05) {
            r.distinct++;
            if (mv[(p.t - t_meas) / 50]) moving_distinct++;
        }
        lp = p.pitch;
        lr = p.roll;
    }
    r.pushes_s = r.pushes / r.secs;
    r.distinct_s = r.distinct / r.secs;
    r.moving_distinct_s = r.moving_secs > 0 ? moving_distinct / r.moving_secs : 0;
    const auto& L = m.kl.live();
    memcpy(r.no_push, L.no_push, sizeof r.no_push);
    r.push_passes = L.push_passes;
    r.att_passes = m.att_passes;
    r.live_frames = L.n;
    if (verbose_print || g_verbose) m.kl.PrintScreens([](const char* l) { printf("    %s\n", l); });
    return r;
}
static void Print(const char* name, const Result& r) {
    printf("  %-26s %.2f pushes/s, %.2f distinct/s (%.2f/s over the %.0f s the input moves), live frames %u | no-push "
           "passes:", name, r.pushes_s, r.distinct_s, r.moving_distinct_s, r.moving_secs, r.live_frames);
    for (int i = 0; i < KeyLatency::kNoPushReasons; i++)
        if (r.no_push[i]) printf(" %s %u", NoPushReasonName(i), r.no_push[i]);
    printf("\n");
}

int main(int argc, char** argv) {
    g_verbose = argc > 1 && !strcmp(argv[1], "-v");
    const Result ramp = Run(Ramp, true, 8000, 48000);
    Print("RAMP 5 deg/s (menu->att)", ramp);
    const Result hand = Run(Hand, false, 8000, 108000, true);
    Print("hand tilt, noisy", hand);
    const Result gentle = Run(SlowHand(777, 0.4, 1.8), false, 8000, 108000, true);
    Print("gentle hand 0.4-1.8 deg/s", gentle);
    const Result slow = Run(SlowHand(4242, 0.3, 0.9), false, 8000, 108000);
    Print("slow hand 0.3-0.9 deg/s", slow);
    const Result still = Run(Still, false, 8000, 68000);
    Print("still in the hand", still);
    CHECK(ramp.distinct_s >= 2.5);
    CHECK(hand.distinct_s >= 2.0 && hand.moving_distinct_s >= 2.5);
    CHECK(gentle.distinct_s >= 2.0 && gentle.moving_distinct_s >= 2.4);
    CHECK(ramp.moving_distinct_s >= 2.6);
    CHECK(slow.moving_distinct_s >= 2.0);
    const Result wander = Run(Wander, false, 8000, 128000);
    Print("desk, +-0.12 deg drift", wander);
    CHECK(still.pushes == 0);
    CHECK(wander.pushes <= 2);
    // every pass on the page is counted once: pushed, or a no-push reason; a still page is held by "rest"; RAMP / a
    // moving hand by the running partial, never by rest
    for (const Result* r : {&ramp, &hand, &gentle, &slow, &still, &wander}) CHECK(r->counted() == r->att_passes);
    CHECK(still.push_passes == 0 && still.no_push[(int)NoPush::kRest] == still.att_passes);
    CHECK(ramp.no_push[(int)NoPush::kRest] == 0 && ramp.no_push[(int)NoPush::kBusyAheadWait] > ramp.att_passes / 2);
    CHECK(ramp.no_push[(int)NoPush::kBusyAhead] > 0 && ramp.push_passes >= 100);
    CHECK(slow.no_push[(int)NoPush::kRest] < slow.att_passes / 5);  // pauses over 1.5 s only (t-0577 rule: 70 %)
    printf("%s\n", g_fail ? "FAILED" : "all epd_loop tests passed");
    return g_fail ? 1 : 0;
}
