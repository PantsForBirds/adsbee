// Host unit test (t-0477) for the remembered settings (ui_settings_store: NVS round trip with a fake), the front-light
// level, and the backup attitude page when the AHRS turns invalid while it is shown (not exportable from the
// simulator as a single-frame state, SPEC §10). Not part of the ESP-IDF build (tools/ is not a source dir).
// From gui/:
//   g++ -std=c++17 -Wall -Itools/parity/stubs -I. -Iscreens -I../fonts -I../fonts/pfont tools/test_ui_settings.cpp
//       ui_settings_store.cpp ui_model.cpp ui_text.cpp ui_draw.cpp ui_shell.cpp screens/scr_*.cpp canvas.cpp
//       ui_primitives.cpp ../fonts/pfont/*.cpp -o test_ui_settings && ./test_ui_settings
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "ui_settings_store.hh"
#include "ui_shell.hh"

using namespace winglet_ui;

static int g_fail = 0;
#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fail++;                                              \
        }                                                          \
    } while (0)

// ---- fakes ----------------------------------------------------------------------------------------------
struct FakeKv : KvStore {
    std::map<std::string, std::string> committed, pending;
    int sets = 0, commits = 0;
    bool GetStr(const char* key, char* out, size_t len) override {
        auto it = committed.find(key);
        if (it == committed.end() || it->second.size() + 1 > len) return false;
        snprintf(out, len, "%s", it->second.c_str());
        return true;
    }
    bool SetStr(const char* key, const char* value) override {
        if (strlen(key) > 15) return false;  // NVS_KEY_NAME_MAX_SIZE - 1
        pending[key] = value;
        sets++;
        return true;
    }
    bool Commit() override {
        for (auto& kv : pending) committed[kv.first] = kv.second;
        pending.clear();
        commits++;
        return true;
    }
};
struct FakeWifi : WifiApSetting {
    bool on = true;
    int sets = 0;
    bool Get(bool* o) override { *o = on; return true; }
    void Set(bool o) override { on = o; sets++; }
};

static bool Same(const Settings& a, const Settings& b) { return !memcmp(a.v, b.v, sizeof a.v); }

// ---- NVS round trip ---------------------------------------------------------------------------------------
static void TestKeys() {
    const char* want[kNumSettings] = {"ui_mode", "ui_aux", "ui_buzzer", "ui_light", "ui_altband", "ui_range", nullptr};
    for (int i = 0; i < kNumSettings; i++) {
        char buf[16];
        const char* k = NvsKeyOf((SettingId)i, buf, sizeof buf);
        if (!want[i]) CHECK(k == nullptr);
        else CHECK(k && !strcmp(k, want[i]));
    }
}

static void TestRoundTrip() {
    FakeKv kv;
    FakeWifi wifi;
    {
        UiSettingsStore store(&kv, &wifi);
        Settings s;
        store.Load(s);
        CHECK(Same(s, Settings()));  // empty NVS, Wi-Fi on: the defaults
        CHECK(kv.sets == 0);
        s.v[kSetMode] = 1;      // GROUND
        s.v[kSetLight] = 3;     // MID
        s.v[kSetAltband] = 2;   // +-5000FT
        s.v[kSetRange] = 3;     // 20NM
        s.v[kSetBuzzer] = 1;    // ON
        s.v[kSetAux] = 2;       // POWER
        store.Save(s);
        CHECK(kv.sets == 6 && kv.commits == 1);
        CHECK(wifi.sets == 0);  // Wi-Fi untouched: no AP restart
        CHECK(kv.committed["ui_mode"] == "GROUND");
        CHECK(kv.committed["ui_light"] == "MID");
        CHECK(kv.committed["ui_altband"] == "+-5000FT");
        CHECK(kv.committed["ui_range"] == "20NM");
        store.Save(s);  // nothing changed: nothing written
        CHECK(kv.sets == 6 && kv.commits == 1);
        s.v[kSetWifi] = 1;  // OFF
        store.Save(s);
        CHECK(wifi.sets == 1 && !wifi.on);
        CHECK(kv.sets == 6 && kv.commits == 1);  // Wi-Fi is not in NVS
        CHECK(kv.committed.count("ui_wifi") == 0);
    }
    {
        // "power cycle": a new store over the same NVS
        UiSettingsStore store(&kv, &wifi);
        Settings s;
        CHECK(store.Load(s));
        CHECK(!strcmp(s.Value(kSetMode), "GROUND"));
        CHECK(!strcmp(s.Value(kSetLight), "MID"));
        CHECK(!strcmp(s.Value(kSetAltband), "+-5000FT"));
        CHECK(!strcmp(s.Value(kSetRange), "20NM"));
        CHECK(!strcmp(s.Value(kSetBuzzer), "ON"));
        CHECK(!strcmp(s.Value(kSetAux), "POWER"));
        CHECK(!strcmp(s.Value(kSetWifi), "OFF"));
    }
    {
        // unknown values (a renamed value, a corrupted entry) keep the default; the others still load
        FakeKv bad;
        bad.committed["ui_light"] = "BOGUS";
        bad.committed["ui_range"] = "5NM";
        UiSettingsStore store(&bad, nullptr);
        Settings s;
        store.Load(s);
        CHECK(s.v[kSetLight] == kSettings[kSetLight].def);
        CHECK(!strcmp(s.Value(kSetRange), "5NM"));
        CHECK(s.v[kSetWifi] == kSettings[kSetWifi].def);  // no Wi-Fi source: default
    }
}

// The shell remembers through the store: boot loads it (mode, start range), OK on Settings saves at once.
static void TestShellUsesStore() {
    static UiWork work;
    FakeKv kv;
    kv.committed["ui_mode"] = "GROUND";
    kv.committed["ui_range"] = "40NM";
    FakeWifi wifi;
    UiSettingsStore store(&kv, &wifi);
    Shell* sh = new Shell(work, &store);
    CHECK(sh->Home() == ScreenId::kGsum);
    CHECK(sh->state().range_i == 4);
    UiFrame fr;
    fr.seq = 1;
    Canvas c(176, 264, kRotate270, kWhite);
    sh->Render(c, fr);
    // menu -> Settings (ground menu: Summary, Aircraft list, Traffic map, Diagnostics, Settings)
    auto press = [&](Key k) { sh->OnKey(k, KeyEv::kPress); sh->OnKey(k, KeyEv::kShort); sh->Render(c, fr); };
    press(Key::kBack);
    for (int i = 0; i < 4; i++) press(Key::kDown);
    press(Key::kOk);
    CHECK(sh->Current() == ScreenId::kSettings);
    for (int i = 0; i < 3; i++) press(Key::kDown);  // Light
    press(Key::kOk);                                  // AUTO -> MIN
    CHECK(kv.committed["ui_light"] == "MIN");
    for (int i = 0; i < 3; i++) press(Key::kDown);  // Wi-Fi
    press(Key::kOk);
    CHECK(wifi.sets == 1 && !wifi.on);
    delete sh;
}

// ---- front light ------------------------------------------------------------------------------------------
static void TestFrontLight() {
    Settings s;  // AUTO
    const auto near = [](float a, float b) { return std::fabs(a - b) < 1e-5f; };
    CHECK(near(FrontLightLevel(s, 0.0f), 0.15f));   // dark: dim, not off
    CHECK(near(FrontLightLevel(s, 0.45f), 0.6f));   // peak
    CHECK(near(FrontLightLevel(s, 0.6f), 0.3f));    // half way down the ramp
    CHECK(near(FrontLightLevel(s, 0.75f), 0.0f));   // bright room: off
    CHECK(near(FrontLightLevel(s, 2.0f), 0.0f));
    CHECK(near(FrontLightLevel(s, -1.0f), 0.15f));
    float prev = -1;
    for (int v = 1; v < kSettings[kSetLight].num_values; v++) {  // MIN .. MAX: fixed, rising, ambient ignored
        s.v[kSetLight] = (uint8_t)v;
        const float l = FrontLightLevel(s, 0.9f);
        CHECK(l > prev && l > 0.0f && l <= 1.0f);
        CHECK(near(l, FrontLightLevel(s, 0.0f)));
        prev = l;
    }
    CHECK(near(prev, 1.0f));  // MAX = full
}

// ---- backup attitude: AHRS turns invalid while on the page ------------------------------------------------
static bool InkAt(const Canvas& c, int x, int y) {  // ROTATE_270, ink = bit 0 (as the parity harness)
    const int mx = y, my = 264 - x - 1;
    return !(c.data()[my * 22 + mx / 8] & (0x80 >> (mx % 8)));
}
static int InkIn(const Canvas& c, int x0, int y0, int x1, int y1) {
    int n = 0;
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) n += InkAt(c, x, y);
    return n;
}
static bool SameCanvas(const Canvas& a, const Canvas& b) { return !memcmp(a.data(), b.data(), a.byte_size()); }

static void TestAttitudeTurnsInvalid() {
    static UiWork work;
    Shell* sh = new Shell(work, nullptr);  // cockpit
    UiFrame fr;
    fr.seq = 1;
    fr.t_unix = 1700000000;
    fr.ahrs.valid = true;
    fr.ahrs.pitch_deg = 3;
    fr.ahrs.roll_deg = -12;
    fr.ownship.valid = true;
    fr.ownship.gs_kts = 105;
    fr.ownship.baro_alt_ft = 4520;
    fr.ownship.track_deg = 94;
    Canvas c(176, 264, kRotate270, kWhite);
    auto press = [&](Key k) { sh->OnKey(k, KeyEv::kPress); sh->OnKey(k, KeyEv::kShort); sh->Render(c, fr); };
    sh->Render(c, fr);
    press(Key::kBack);  // menu, row 1 = Backup attitude
    press(Key::kOk);
    CHECK(sh->Current() == ScreenId::kAtt);
    const int adi_valid = InkIn(c, 67, 100, 171, 134);  // ground dither under the horizon
    CHECK(adi_valid > 200);

    // the AHRS fails: the page stays (no jump while the pilot looks at it) and says so
    fr.ahrs.valid = false;
    fr.seq++;
    sh->Render(c, fr);
    CHECK(sh->Current() == ScreenId::kAtt);
    Hints h;
    sh->GetHints(h);
    CHECK(!h.up.on && !h.ok.on && !h.down.on && h.back.on && !strcmp(h.back.w, "Back"));
    CHECK(InkIn(c, 32, 22, 217, 40) > 50);     // "ATTITUDE NOT VALID" (t-0579)
    CHECK(InkIn(c, 32, 46, 217, 57) > 30);     // the reason: "No attitude data"
    CHECK(InkIn(c, 32, 165, 217, 175) > 50);   // footer: "This page leaves the menu ..."
    CHECK(InkIn(c, 32, 14, 217, 21) == 0);     // no ADI, tapes or readouts left behind
    CHECK(InkIn(c, 32, 59, 217, 151) == 0);    // (no reason given: no countdown, no numbers)
    {
        // turning without GNSS: the reason, the countdown and the live pitch / roll (t-0579)
        UiFrame f2 = fr;
        f2.ahrs.invalid_reason = 1;
        f2.ahrs.invalid_left_s = 6.2;
        f2.seq++;
        Canvas c3(176, 264, kRotate270, kWhite);
        sh->Render(c3, f2);
        CHECK(InkIn(c3, 32, 59, 217, 70) > 30);    // "the level would drift"
        CHECK(InkIn(c3, 32, 80, 217, 104) > 50);   // "Valid again in 7 s"
        CHECK(InkIn(c3, 32, 114, 217, 125) > 30);  // "Pitch .. Roll .."
        CHECK(InkIn(c3, 67, 126, 171, 134) == 0);  // still no horizon
        fr.seq = f2.seq + 1;
    }
    sh->Render(c, fr);
    CHECK(InkIn(c, 31, 0, 218, 12) > 1000);    // title bar and NOT FOR NAVIGATION stay
    CHECK(InkIn(c, 31, 152, 218, 163) > 1000);

    // identical to the page drawn with the AHRS already invalid
    {
        static UiWork work2;
        Shell* ref = new Shell(work2, nullptr);
        Canvas c2(176, 264, kRotate270, kWhite);
        ref->Render(c2, fr);
        ref->Go(ScreenId::kAtt);
        ref->Render(c2, fr);
        CHECK(SameCanvas(c, c2));
        delete ref;
    }

    // Back: the menu, with the row unavailable (no OK hint)
    press(Key::kBack);
    CHECK(sh->Current() == ScreenId::kMenu);
    sh->GetHints(h);
    CHECK(!h.ok.on);
    press(Key::kOk);
    CHECK(sh->Current() == ScreenId::kMenu);  // OK does nothing on the unavailable row

    // the AHRS recovers: the row opens the page again and the ADI is back
    fr.ahrs.valid = true;
    fr.seq++;
    sh->Render(c, fr);
    press(Key::kOk);
    CHECK(sh->Current() == ScreenId::kAtt);
    CHECK(InkIn(c, 67, 100, 171, 134) == adi_valid);
    delete sh;
}

// ---- press-edge firing (t-0560) ------------------------------------------------------------------------------
// Shell::OnKeys: a key without a long-press meaning on the current screen acts on the debounced press edge, once;
// Back (except on Menu) and OK on a home screen keep release / long-press behaviour.
static void TestPressEdge() {
    static UiWork work;
    FakeKv kv;
    kv.committed["ui_mode"] = "GROUND";
    FakeWifi wifi;
    UiSettingsStore store(&kv, &wifi);
    Shell* sh = new Shell(work, &store);
    UiFrame fr;
    fr.seq = 1;
    Canvas c(176, 264, kRotate270, kWhite);
    sh->Render(c, fr);
    ButtonDebouncer keys;
    uint32_t t = 0;
    // hold bit for hold_ms then release; returns the fires seen and the screen while still held / after release
    struct Out { uint8_t edge = 0, rel = 0, lng = 0; ScreenId held, after; int frames_held = 0; };
    auto hold = [&](int bit, uint32_t hold_ms, bool press_edge) {
        Out o;
        const uint8_t down = (uint8_t)(0x0F & ~(1u << bit));
        for (uint32_t e = 0; e < hold_ms; e += 5, t += 5) {
            keys.Update(down, t);
            Shell::KeyFires f;
            if (sh->OnKeys(keys, press_edge, &f)) { o.frames_held += (f.press_edge | f.longp) != 0; sh->Render(c, fr); }
            o.edge |= f.press_edge; o.lng |= f.longp; o.rel |= f.release;
        }
        o.held = sh->Current();
        for (int i = 0; i < 20; i++, t += 5) {
            keys.Update(0x0F, t);
            Shell::KeyFires f;
            if (sh->OnKeys(keys, press_edge, &f)) sh->Render(c, fr);
            o.edge |= f.press_edge; o.lng |= f.longp; o.rel |= f.release;
        }
        o.after = sh->Current();
        return o;
    };
    keys.Update(0x0F, t);
    CHECK(sh->Current() == ScreenId::kGsum && sh->HasLongMeaning(Key::kBack) && sh->HasLongMeaning(Key::kOk));
    CHECK(!sh->HasLongMeaning(Key::kUp) && !sh->HasLongMeaning(Key::kDown));
    // Back on home: release-based, the menu appears after the release
    Out o = hold(0, 150, true);
    CHECK(o.edge == 0 && o.rel == 1 && o.held == ScreenId::kGsum && o.after == ScreenId::kMenu);
    // on Menu, Back has no long meaning: acts at the press edge (back home while still held), once
    CHECK(!sh->HasLongMeaning(Key::kBack));
    o = hold(0, 150, true);
    CHECK(o.edge == 1 && o.rel == 0 && o.held == ScreenId::kGsum && o.after == ScreenId::kGsum);
    // menu again; Down x4 on press edges -> Settings row, held 1 s: one action only (no long, no release)
    hold(0, 100, true);
    for (int i = 0; i < 3; i++) CHECK(hold(1, 100, true).edge == 2);
    o = hold(1, 1000, true);
    CHECK(o.edge == 2 && o.lng == 0 && o.rel == 0 && o.frames_held == 1);
    hold(2, 100, true);  // OK on Menu: no long meaning -> press edge
    CHECK(sh->Current() == ScreenId::kSettings);
    // Settings: Up / Down / OK act on the press edge; Back still goes back (release)
    CHECK(!sh->HasLongMeaning(Key::kOk) && sh->HasLongMeaning(Key::kBack));
    hold(0, 100, true);
    CHECK(sh->Current() == ScreenId::kMenu);
    hold(0, 100, true);  // Back on Menu -> home
    CHECK(sh->Current() == ScreenId::kGsum);
    // OK long on home -> Options (never a press-edge short)
    o = hold(2, 1000, true);
    CHECK(o.edge == 0 && o.lng == 4 && o.rel == 0 && o.held == ScreenId::kOptions);
    hold(0, 100, true);
    CHECK(sh->Current() == ScreenId::kGsum);
    // press_edge off: Down fires on the release (t-0550 behaviour)
    hold(0, 100, false);
    o = hold(1, 150, false);
    CHECK(o.edge == 0 && o.rel == 2);
    delete sh;
}

// ---- pre-empted long-meaning keys (t-0572) ------------------------------------------------------------------------
// Shell::OnKeys(preempt): Back / OK with a long meaning act on the press edge; a completed hold restores the state of
// before the press and runs the long action, so every key sequence ends in the same screen and pixels as without
// pre-emption (the t-0560 release grammar), only sooner.
struct KeyRig {
    UiWork work;
    FakeKv kv;
    FakeWifi wifi;
    UiSettingsStore* store = nullptr;
    Shell* sh = nullptr;
    UiFrame fr;
    Canvas c{176, 264, kRotate270, kWhite};
    ButtonDebouncer keys;
    uint32_t t = 0;
    bool preempt;
    KeyRig(const char* mode, bool pre) : preempt(pre) {
        if (mode) kv.committed["ui_mode"] = mode;
        store = new UiSettingsStore(&kv, &wifi);
        sh = new Shell(work, mode ? store : nullptr);
        fr.seq = 1;
        sh->Render(c, fr);
        keys.Update(0x0F, t);
    }
    ~KeyRig() { delete sh; delete store; }
    // hold bit for hold_ms; returns the screen 60 ms into the hold (just after the debounced press edge)
    ScreenId Hold(int bit, uint32_t hold_ms) {
        const uint8_t down = (uint8_t)(0x0F & ~(1u << bit));
        ScreenId early = ScreenId::kNone;
        for (uint32_t e = 0; e < hold_ms; e += 5, t += 5) {
            keys.Update(down, t);
            if (sh->OnKeys(keys, true, nullptr, preempt)) sh->Render(c, fr);
            if (e == 60) early = sh->Current();
        }
        for (int i = 0; i < 20; i++, t += 5) {
            keys.Update(0x0F, t);
            if (sh->OnKeys(keys, true, nullptr, preempt)) sh->Render(c, fr);
        }
        return early;
    }
};
static void TestPreempt() {
    enum { B = 0, D = 1, O = 2, U = 3 };
    struct Step { int bit; uint32_t ms; };
    // short and long Back / OK on homes and pages, both UI modes (cockpit: traffic home; ground: gsum home)
    const std::vector<std::vector<Step>> seqs = {
        {{O, 120}, {B, 120}},                         // traffic -> status -> traffic (the reported map->status)
        {{O, 1000}, {B, 120}},                        // hold OK on traffic: Options, back
        {{B, 120}, {B, 120}},                         // Back on home: Menu; Back on Menu: home
        {{B, 1000}, {D, 100}, {O, 100}, {B, 120}},    // hold Back on home: Menu, Down, OK = a menu entry, Back
        {{O, 120}, {B, 1000}, {B, 120}, {B, 120}},    // status, hold Back: Menu over status; Back x2
        {{O, 120}, {O, 120}, {B, 120}},               // status, OK on status (no long meaning), Back
        {{O, 900}, {U, 100}, {O, 100}, {B, 900}},     // Options via hold, Up, OK (a setting), hold Back
        {{B, 790}, {B, 120}},                         // just under the long-press time: a short
        {{B, 810}, {B, 120}},                         // just over
    };
    for (const char* mode : {(const char*)nullptr, "GROUND", "FEEDER"}) {
        for (size_t si = 0; si < seqs.size(); si++) {
            KeyRig a(mode, true), r(mode, false);
            for (const Step& st : seqs[si]) {
                const ScreenId before = a.sh->Current();
                const ScreenId early = a.Hold(st.bit, st.ms);
                r.Hold(st.bit, st.ms);
                // the short action shows at the press edge already (Back / OK on a screen where they change screens)
                if ((st.bit == B || st.bit == O) && a.sh->HasLongMeaning(st.bit == B ? Key::kBack : Key::kOk) == false &&
                    st.ms < 800 && a.sh->Current() != before)
                    CHECK(early == a.sh->Current());
                CHECK(a.sh->Current() == r.sh->Current());
                if (a.sh->Current() != r.sh->Current() || !SameCanvas(a.c, r.c)) {
                    printf("  preempt mismatch: mode %s seq %zu step bit %d %u ms: %s vs %s\n", mode ? mode : "cockpit", si,
                           st.bit, (unsigned)st.ms, ScreenName(a.sh->Current()), ScreenName(r.sh->Current()));
                }
                CHECK(SameCanvas(a.c, r.c));
            }
        }
    }
    // the reported case, timed: OK on the traffic home changes screen at the press edge with PREEMPT, at the release
    // without it
    {
        KeyRig a(nullptr, true), r(nullptr, false);
        CHECK(a.sh->Current() == ScreenId::kTraffic && a.sh->HasLongMeaning(Key::kOk));
        CHECK(a.Hold(O, 150) == ScreenId::kStatus && a.sh->Current() == ScreenId::kStatus);
        CHECK(r.Hold(O, 150) == ScreenId::kTraffic && r.sh->Current() == ScreenId::kStatus);
        // Back on status: also at the press edge (Back has a long meaning on every screen but Menu)
        CHECK(a.Hold(B, 150) == ScreenId::kTraffic);
        CHECK(r.Hold(B, 150) == ScreenId::kStatus && r.sh->Current() == ScreenId::kTraffic);
        // hold OK: Status at the press edge, then Options over the traffic home (not over Status)
        CHECK(a.Hold(O, 1000) == ScreenId::kStatus && a.sh->Current() == ScreenId::kOptions);
        a.Hold(B, 120);
        CHECK(a.sh->Current() == ScreenId::kTraffic);
        // hold Back on Status: Traffic at the press edge, then Menu; Back from Menu returns to Status (the stack of
        // before the press), as without pre-emption
        a.Hold(O, 120);
        CHECK(a.Hold(B, 1000) == ScreenId::kTraffic && a.sh->Current() == ScreenId::kMenu);
        a.Hold(B, 120);
        CHECK(a.sh->Current() == ScreenId::kStatus);
        // KeyFires: a pre-empted key reports press_edge, never a release; its long press reports longp
        a.Hold(B, 120);
        CHECK(a.sh->Current() == ScreenId::kTraffic);
        Shell::KeyFires f;
        uint8_t edge = 0, rel = 0, lng = 0;
        for (uint32_t e = 0; e < 1000; e += 5, a.t += 5) {
            a.keys.Update(0x0F & ~(1u << O), a.t);
            f = Shell::KeyFires();
            a.sh->OnKeys(a.keys, true, &f, true);
            edge |= f.press_edge; rel |= f.release; lng |= f.longp;
        }
        for (int i = 0; i < 20; i++, a.t += 5) {
            a.keys.Update(0x0F, a.t);
            f = Shell::KeyFires();
            a.sh->OnKeys(a.keys, true, &f, true);
            edge |= f.press_edge; rel |= f.release; lng |= f.longp;
        }
        CHECK(edge == 4 && rel == 0 && lng == 4);
    }
}

int main() {
    TestPreempt();
    TestPressEdge();
    TestKeys();
    TestRoundTrip();
    TestShellUsesStore();
    TestFrontLight();
    TestAttitudeTurnsInvalid();
    if (g_fail) {
        printf("test_ui_settings: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("test_ui_settings: all passed\n");
    return 0;
}
