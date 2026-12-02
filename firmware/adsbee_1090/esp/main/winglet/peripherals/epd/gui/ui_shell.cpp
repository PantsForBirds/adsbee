// Port of makeConcept().create() (simulator src/concepts/wl/product.js, concept #5 "Production").
#include "ui_shell.hh"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>

namespace winglet_ui {

static const char* const kScreenNames[] = {"traffic", "status", "gsum",     "glist",   "gcard", "feeder",
                                           "finfo",   "menu",   "settings", "options", "diag",  "att",
                                           "gopts",   "gclear", "gresult"};
const char* ScreenName(ScreenId s) { return s < ScreenId::kCount ? kScreenNames[(int)s] : "none"; }

const char* const kDiagPageNames[kDiagPages] = {"Radios", "GNSS", "Power", "Network", "Sensors"};

const char* const kSettingHelp[kNumSettings] = {
    "The home screen at power-on", "What the AUX light shows", "Sound for traffic warnings",
    "Screen light (Auto: by daylight)", "Traffic drawn, by altitude", "Traffic range at power-on",
    "Wi-Fi for the EFB and web page",
};

static const ScreenDef* const kScreens[(int)ScreenId::kCount] = {
    &kTrafficScreen, &kStatusScreen, &kGsumScreen,     &kGlistScreen,   &kGcardScreen, &kFeederScreen,
    &kFinfoScreen,   &kMenuScreen,   &kSettingsScreen, &kOptionsScreen, &kDiagScreen,  &kAttScreen,
    &kGoptsScreen,   &kGclearScreen, &kGresultScreen,
};
static_assert(sizeof(kScreenNames) / sizeof(kScreenNames[0]) == (int)ScreenId::kCount, "a name per screen");

void SetHint(Hint& h, const char* w, const char* sub, const char* hold) {
    h.on = true;
    snprintf(h.w, sizeof h.w, "%s", w ? w : "");
    snprintf(h.sub, sizeof h.sub, "%s", sub ? sub : "");
    snprintf(h.hold, sizeof h.hold, "%s", hold ? hold : "");
}

void RangeHint(const UiState& st, int d, Hint& h) {
    const int j = st.range_i + d;
    if (j < 0 || j >= kNumRanges) { SetHint(h, d < 0 ? "In" : "Out", "at end"); return; }
    char sub[16];
    snprintf(sub, sizeof sub, "%d NM", kRangesNm[j]);
    SetHint(h, d < 0 ? "In" : "Out", sub);
}

int OptionsOf(Mode m, SettingId* out) {
    if (m == Mode::kCockpit) { out[0] = kSetLight; out[1] = kSetAltband; out[2] = kSetBuzzer; return 3; }
    out[0] = kSetLight;
    return 1;
}

// String.prototype.localeCompare for callsigns (ICU root collation, primary then tertiary level): spaces and
// punctuation before digits before letters, letters case-blind first, then lower before upper case.
static int CollClass(unsigned char ch) { return std::isdigit(ch) ? 1 : std::isalpha(ch) ? 2 : 0; }
static int LocaleCompare(const char* a, const char* b) {
    for (size_t i = 0;; i++) {
        const unsigned char x = a[i], y = b[i];
        if (!x || !y) {
            if (x || y) return x ? 1 : -1;
            break;
        }
        const int cx = CollClass(x), cy = CollClass(y);
        if (cx != cy) return cx < cy ? -1 : 1;
        const int lx = std::tolower(x), ly = std::tolower(y);
        if (lx != ly) return lx < ly ? -1 : 1;
    }
    for (size_t i = 0; a[i] && b[i]; i++)
        if (a[i] != b[i]) return std::islower((unsigned char)a[i]) ? -1 : 1;  // tertiary: lower case first
    return 0;
}

int SortedAircraft(const Derived& D, int* idx) {
    const int n = D.T.num_all;
    for (int i = 0; i < n; i++) idx[i] = i;
    std::stable_sort(idx, idx + n, [&D](int ia, int ib) {
        const TrafficItem& a = D.T.all[ia];
        const TrafficItem& b = D.T.all[ib];
        const bool na = IsNull(a.dist), nb = IsNull(b.dist);
        if (na != nb) return nb;  // positioned first
        const double da = na ? 0 : a.dist, db = nb ? 0 : b.dist;
        if (da != db) return da < db;
        char ca[16], cb[16];
        return LocaleCompare(CallsignOf(ca, sizeof ca, *a.t), CallsignOf(cb, sizeof cb, *b.t)) < 0;
    });
    return n;
}

int SelectedAircraft(const UiState& st, const Derived& D, int* idx, int* n_out) {
    const int n = SortedAircraft(D, idx);
    *n_out = n;
    if (st.card_hex[0]) {
        for (int i = 0; i < n; i++)
            if (!std::strcmp(D.T.all[idx[i]].t->hex, st.card_hex)) return i;
    }
    const int i = std::min(st.list_sel, n - 1);
    return i >= 0 ? i : -1;
}

// ---- the shell -------------------------------------------------------------------------------------------
Shell::Shell(UiWork& work, SettingsStore* store, DeviceActions* actions)
    : work_(work), store_(store), actions_(actions) {
    if (store_) store_->Load(st_.settings);
    st_.mem.last_upd = work_.last_upd;
    st_.range_i = std::max(0, RangeIndexOfSetting(st_.settings));
}

ScreenId Shell::Home() const {
    switch (st_.settings.mode()) {
        case Mode::kGround: return ScreenId::kGsum;
        case Mode::kFeeder: return ScreenId::kFeeder;
        default: return ScreenId::kTraffic;  // C3-1: the cockpit home is the traffic screen
    }
}
ScreenId Shell::Current() const { return st_.screen == ScreenId::kNone ? Home() : st_.screen; }

void Shell::Go(ScreenId s) {
    if (st_.depth < 8) st_.stack[st_.depth++] = Current();
    st_.screen = s;
    st_.full = true;
    st_.dirty = true;
}
void Shell::Back() {
    if (Current() == Home() && !st_.depth) { Go(ScreenId::kMenu); return; }  // Back on a home = menu
    st_.screen = st_.depth ? st_.stack[--st_.depth] : Home();
    st_.full = true;
    st_.dirty = true;
    if (Current() == Home()) { st_.depth = 0; st_.screen = ScreenId::kNone; }
}
void Shell::OpenFromMenu(ScreenId s) {
    // a page opened from the menu goes Back to the menu, then the home
    if (s == Home()) { st_.depth = 0; st_.screen = ScreenId::kNone; }
    else { st_.stack[0] = Home(); st_.stack[1] = ScreenId::kMenu; st_.depth = 2; st_.screen = s; }
    st_.full = true;
    st_.dirty = true;
}
void Shell::SettingChanged(SettingId id) {
    st_.saved_note = true;
    st_.dirty = true;
    if (store_) store_->Save(st_.settings);
    if (id == kSetMode) {
        const ScreenId was = Current();
        st_.depth = 0;
        st_.screen = was == ScreenId::kMenu ? ScreenId::kMenu : ScreenId::kSettings;
        st_.stack[0] = Home();  // the NEW mode's home
        st_.depth = 1;
        st_.full = true;
    }
    if (id == kSetRange) st_.range_i = RangeIndexOfSetting(st_.settings);
}
void Shell::SetMode(Mode m) {
    st_.settings.v[kSetMode] = (uint8_t)m;
    st_.depth = 0;
    st_.screen = ScreenId::kNone;
    st_.full = true;
    st_.dirty = true;
}

void Shell::OnKey(Key k, KeyEv ev) {
    const int b = (int)k;
    if (ev == KeyEv::kPress) {
        st_.swallow = -1;
        // the first press while a Warning sounds only silences it (C1-15 A); the banner stays
        if (have_d_ && D_.sounding) {
            for (int i = 0; i < D_.num_alerts; i++)
                if (D_.alerts[i].sound) st_.mem.Silence(D_.alerts[i].id);
            st_.swallow = b;
            st_.dirty = true;
        }
        return;
    }
    if (st_.swallow == b) return;  // the rest of the silencing press does nothing
    if (!have_d_) return;
    if (ev == KeyEv::kLong) {
        if (k == Key::kBack && Current() != ScreenId::kMenu) {
            const ScreenId from = Current();
            if (from == Home()) st_.depth = 0;
            else { st_.stack[0] = Home(); st_.stack[1] = from; st_.depth = 2; }
            st_.screen = ScreenId::kMenu;
            st_.menu_sel = 0;
            st_.full = true;
            st_.dirty = true;
        } else if (k == Key::kOk && st_.is_home && Current() != ScreenId::kOptions) {
            if (st_.depth < 8) st_.stack[st_.depth++] = Current();
            st_.screen = ScreenId::kOptions;
            st_.opt_sel = 0;
            st_.dirty = true;
        } else if (k == Key::kOk && Current() == ScreenId::kDiag) {
            Ctx ctx{nullptr, D_, st_, *this};
            if (GnssDetailOk(ctx)) {  // t-0533: GNSS options from the GNSS page (C or All)
                Go(ScreenId::kGopts);
                st_.gnss_opt_sel = 0;
            }
        }
        return;
    }
    st_.saved_note = false;
    Ctx ctx{nullptr, D_, st_, *this};
    kScreens[(int)Current()]->key(ctx, k);
    st_.dirty = true;
}

bool Shell::HasLongMeaning(Key k) {
    const ScreenId cur = Current();
    if (k == Key::kBack) return cur != ScreenId::kMenu;
    if (k == Key::kOk) {
        if (cur == Home() && cur != ScreenId::kOptions) return true;
        if (cur == ScreenId::kDiag && have_d_) {
            Ctx ctx{nullptr, D_, st_, *this};
            return GnssDetailOk(ctx);
        }
    }
    return false;
}

bool Shell::CanPreempt(Key k) {
    // Every short action of a key that has a long meaning is navigation or view state (checked per screen, t-0572):
    // Back = Shell::Back() (Gcard also resets its list selection; Gresult skips the options page), Diag Back / OK = the
    // GNSS detail flag, OK on a home = Status (traffic) / the list (ground) / the info page (feeder). A future screen
    // whose short action saves a setting or calls a device action must return false here.
    if (!HasLongMeaning(k)) return false;
    return k == Key::kBack || k == Key::kOk;
}

void Shell::SaveNav(NavState& n) const {
    memcpy(n.stack, st_.stack, sizeof n.stack);
    n.depth = st_.depth;
    n.screen = st_.screen;
    n.range_i = st_.range_i;
    n.list_sel = st_.list_sel;
    n.list_top = st_.list_top;
    memcpy(n.card_hex, st_.card_hex, sizeof n.card_hex);
    n.menu_sel = st_.menu_sel;
    n.menu_top = st_.menu_top;
    n.set_sel = st_.set_sel;
    n.opt_sel = st_.opt_sel;
    n.diag_page = st_.diag_page;
    n.gnss_opt_sel = st_.gnss_opt_sel;
    n.gnss_detail = st_.gnss_detail;
    n.is_home = st_.is_home;
    n.saved_note = st_.saved_note;
}

void Shell::RestoreNav(const NavState& n) {
    memcpy(st_.stack, n.stack, sizeof n.stack);
    st_.depth = n.depth;
    st_.screen = n.screen;
    st_.range_i = n.range_i;
    st_.list_sel = n.list_sel;
    st_.list_top = n.list_top;
    memcpy(st_.card_hex, n.card_hex, sizeof n.card_hex);
    st_.menu_sel = n.menu_sel;
    st_.menu_top = n.menu_top;
    st_.set_sel = n.set_sel;
    st_.opt_sel = n.opt_sel;
    st_.diag_page = n.diag_page;
    st_.gnss_opt_sel = n.gnss_opt_sel;
    st_.gnss_detail = n.gnss_detail;
    st_.is_home = n.is_home;
    st_.saved_note = n.saved_note;
    st_.full = true;
    st_.dirty = true;
}

bool Shell::OnKeys(ButtonDebouncer& keys, bool press_edge, KeyFires* out, bool preempt) {
    static const Key kKeyOfBit[4] = {Key::kBack, Key::kDown, Key::kOk, Key::kUp};
    KeyFires f;
    bool any = false;
    // a pre-empted key that was released before its long press: nothing left to replace
    if (preempt_bit_ >= 0 && (keys.stable() & (1u << preempt_bit_))) preempt_bit_ = -1;
    for (int b = 0; b < 4; b++) {
        const uint8_t m = (uint8_t)(1u << b);
        const Key k = kKeyOfBit[b];
        if (keys.press_events() & m) {
            if (preempt_bit_ == b) preempt_bit_ = -1;
            OnKey(k, KeyEv::kPress);
            any = true;
            if (press_edge && !HasLongMeaning(k)) {
                keys.Consume(m);  // no short / long event for the rest of this hold
                OnKey(k, KeyEv::kShort);
                f.press_edge |= m;
            } else if (press_edge && preempt && st_.swallow != b && CanPreempt(k)) {
                // t-0572: act now; a completed long press restores this state and replaces the result
                SaveNav(preempt_nav_);
                preempt_bit_ = b;
                keys.SuppressShort(m);
                OnKey(k, KeyEv::kShort);
                f.press_edge |= m;
            }
        }
        if (keys.long_press_events() & m) {
            if (preempt_bit_ == b) {
                RestoreNav(preempt_nav_);
                preempt_bit_ = -1;
            }
            OnKey(k, KeyEv::kLong);
            any = true;
            f.longp |= m;
        }
        if (keys.short_events() & m) { OnKey(k, KeyEv::kShort); any = true; f.release |= m; }
    }
    if (out) *out = f;
    return any;
}

void Shell::DeriveFrame(const UiFrame& fr) {
    Derive(fr, st_.mem, st_.settings, work_, D_);
    have_d_ = true;
    char key[20] = "";
    if (D_.warning >= 0) snprintf(key, sizeof key, "%s%s", D_.alerts[D_.warning].id, D_.sounding ? "!" : "");
    if (std::strcmp(key, st_.last_warn)) {
        st_.urgent = true;
        snprintf(st_.last_warn, sizeof st_.last_warn, "%s", key);
    }
}

void Shell::Update(const UiFrame& fr) { DeriveFrame(fr); }

void Shell::GetHints(Hints& h) {
    h = Hints();
    if (!have_d_) return;
    Ctx ctx{nullptr, D_, st_, *this};
    kScreens[(int)Current()]->hints(ctx, h);
}

void Shell::Render(Canvas& c, const UiFrame& fr) {
    DeriveFrame(fr);
    const ScreenId name = Current();
    st_.is_home = name == Home();
    c.Clear(kWhite);
    Ctx ctx{&c, D_, st_, *this};
    kScreens[(int)name]->draw(ctx);
    DrawStatusColumn(c, D_);
    Hints h;
    kScreens[(int)name]->hints(ctx, h);
    DrawHints(c, h);
    st_.dirty = false;
}

}  // namespace winglet_ui
