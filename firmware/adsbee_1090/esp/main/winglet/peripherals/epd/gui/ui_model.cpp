// Port of the simulator's src/concepts/wl/model.js (concept #5). Keep the two in step: the host parity
// harness (gui/tools/parity/) compares the rendered pixels of every state with the simulator.
#include "ui_model.hh"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace winglet_ui {

static constexpr double kPi = 3.141592653589793;  // Math.PI

// ---- JavaScript-compatible number helpers --------------------------------------------------------
double JsRound(double v) { return std::floor(v + 0.5); }

double JsHypot(double a, double b) {
    // V8 Math.hypot: normalise by the largest magnitude, Kahan-sum the squares, sqrt, scale back.
    if (std::isnan(a) || std::isnan(b)) return NAN;
    const double aa = std::fabs(a), ab = std::fabs(b);
    const double mx = aa > ab ? aa : ab;
    if (std::isinf(mx)) return INFINITY;
    if (mx == 0) return 0;
    double sum = 0, comp = 0;
    const double v[2] = {aa, ab};
    for (double x : v) {
        const double n = x / mx;
        const double summand = n * n - comp;
        const double prelim = sum + summand;
        comp = (prelim - sum) - summand;
        sum = prelim;
    }
    return std::sqrt(sum) * mx;
}

double JsMod(double a, double b) { return std::fmod(a, b); }

const char* JsToFixed(char* buf, size_t len, double v, int digits) {
    if (std::isnan(v)) { snprintf(buf, len, "NaN"); return buf; }
    const bool neg = v < 0;
    const double x = std::fabs(v);
    // n = the integer nearest x * 10^d; on an exact tie JavaScript takes the larger n (away from zero).
    const double scale = std::pow(10.0, digits);
    double n = std::floor(x * scale);
    // decide with exact arithmetic where it matters: compare x with (n + 0.5) / scale via long double
    const long double lx = (long double)x * (long double)scale;
    const long double frac = lx - (long double)n;
    if (frac > 0.5L) n += 1;
    else if (frac == 0.5L) n += 1;
    else if (frac < 0.5L) { /* keep */ }
    char tmp[48];
    snprintf(tmp, sizeof tmp, "%.0f", n);
    // insert the decimal point
    char out[64];
    size_t o = 0;
    if (neg && n != 0) out[o++] = '-';
    else if (neg && n == 0) {
        // (-0.001).toFixed(2) is "-0.00" in JavaScript
        out[o++] = '-';
    }
    const size_t L = std::strlen(tmp);
    if (digits == 0) {
        for (size_t i = 0; i < L; i++) out[o++] = tmp[i];
    } else {
        if (L <= (size_t)digits) {
            out[o++] = '0';
            out[o++] = '.';
            for (size_t i = 0; i < (size_t)digits - L; i++) out[o++] = '0';
            for (size_t i = 0; i < L; i++) out[o++] = tmp[i];
        } else {
            for (size_t i = 0; i < L - digits; i++) out[o++] = tmp[i];
            out[o++] = '.';
            for (size_t i = L - digits; i < L; i++) out[o++] = tmp[i];
        }
    }
    out[o] = 0;
    snprintf(buf, len, "%s", out);
    return buf;
}

const char* JsLocaleInt(char* buf, size_t len, double v) {
    const double r = JsRound(v);
    char tmp[32];
    snprintf(tmp, sizeof tmp, "%.0f", std::fabs(r));
    const size_t L = std::strlen(tmp);
    char out[40];
    size_t o = 0;
    if (r < 0) out[o++] = '-';
    for (size_t i = 0; i < L; i++) {
        out[o++] = tmp[i];
        const size_t rest = L - 1 - i;
        if (rest > 0 && rest % 3 == 0) out[o++] = ',';
    }
    out[o] = 0;
    snprintf(buf, len, "%s", out);
    return buf;
}

// ---- settings ----------------------------------------------------------------------------------------
static const char* const kModeV[] = {"COCKPIT", "GROUND", "FEEDER"};
static const char* const kAuxV[] = {"OFF", "TRAFFIC", "POWER"};
static const char* const kBuzzerV[] = {"OFF", "ON"};
static const char* const kLightV[] = {"AUTO", "MIN", "LOW", "MID", "HIGH", "MAX"};
static const char* const kAltbandV[] = {"ALL", "+-2000FT", "+-5000FT"};
static const char* const kRangeV[] = {"2NM", "5NM", "10NM", "20NM", "40NM"};
static const char* const kWifiV[] = {"ON", "OFF"};
const SettingDef kSettings[kNumSettings] = {
    {"mode", "Mode", kModeV, 3, 0},
    {"aux", "AUX light", kAuxV, 3, 0},
    {"buzzer", "Traffic buzzer", kBuzzerV, 2, 0},
    {"light", "Light", kLightV, 6, 0},
    {"altband", "Altitude band", kAltbandV, 3, 0},
    {"range", "Start range", kRangeV, 5, 2},
    {"wifi", "Wi-Fi", kWifiV, 2, 0},
};
const int kRangesNm[kNumRanges] = {2, 5, 10, 20, 40};

Settings::Settings() {
    for (int i = 0; i < kNumSettings; i++) v[i] = kSettings[i].def;
}
void Settings::Cycle(SettingId id, int dir) {
    const int n = kSettings[id].num_values;
    v[id] = (uint8_t)(((int)v[id] + dir + n) % n);
}
int RangeIndexOfSetting(const Settings& s) {
    const int nm = atoi(s.Value(kSetRange));
    for (int i = 0; i < kNumRanges; i++)
        if (kRangesNm[i] == nm) return i;
    return 0;  // Math.max(0, indexOf) in the simulator
}

const char* ShowValue(char* buf, size_t len, const char* v) {
    const size_t L = std::strlen(v);
    if (L > 4 && v[0] == '+' && v[1] == '-' && std::strcmp(v + L - 2, "FT") == 0) {
        char num[16] = {};
        std::memcpy(num, v + 2, std::min(L - 4, sizeof num - 1));
        char loc[24];
        snprintf(buf, len, "+/-%s ft", JsLocaleInt(loc, sizeof loc, atof(num)));
        return buf;
    }
    if (L > 2 && std::strcmp(v + L - 2, "NM") == 0 && std::isdigit((unsigned char)v[0])) {
        snprintf(buf, len, "%.*s NM", (int)(L - 2), v);
        return buf;
    }
    size_t o = 0;
    for (size_t i = 0; i < L && o + 1 < len; i++) buf[o++] = i == 0 ? v[i] : (char)std::tolower((unsigned char)v[i]);
    buf[o] = 0;
    return buf;
}

// ---- formatters ----------------------------------------------------------------------------------------
const char* Clock(char* buf, size_t len, double t_unix) {
    // new Date(t * 1000).toISOString().slice(11, 16): UTC hours and minutes of the whole millisecond
    const double ms = std::trunc(t_unix * 1000);
    long long s = (long long)std::floor(ms / 1000);
    long long sod = ((s % 86400) + 86400) % 86400;
    snprintf(buf, len, "%02d:%02d", (int)(sod / 3600), (int)((sod % 3600) / 60));
    return buf;
}
const char* RelAltTag(char* buf, size_t len, double ft) {
    if (IsNull(ft)) { snprintf(buf, len, "--"); return buf; }
    double h = std::max(-99.0, std::min(99.0, JsRound(ft / 100)));
    snprintf(buf, len, "%s%02d", h < 0 ? "-" : "+", (int)std::fabs(h));
    return buf;
}
const char* FmtNm(char* buf, size_t len, double d) {
    if (IsNull(d)) { snprintf(buf, len, "--"); return buf; }
    if (d < 0.1) return JsToFixed(buf, len, d, 2);
    if (d < 10) return JsToFixed(buf, len, d, 1);
    snprintf(buf, len, "%.0f", JsRound(d));
    return buf;
}
const char* FmtFt(char* buf, size_t len, double ft) {
    if (IsNull(ft)) { snprintf(buf, len, "--"); return buf; }
    return JsLocaleInt(buf, len, ft);
}
const char* FmtDur(char* buf, size_t len, double min) {
    if (IsNull(min) || min < 0) { snprintf(buf, len, "--"); return buf; }
    const int h = (int)std::floor(min / 60);
    const int m = (int)JsRound(JsMod(min, 60));
    if (h) snprintf(buf, len, "%d h %02d min", h, m);
    else snprintf(buf, len, "%d min", m);
    return buf;
}
const char* ColumnTime(char* buf, size_t len, double min) {
    if (IsNull(min) || min < 0) { if (len) buf[0] = 0; return buf; }
    const double m = JsRound(min);
    if (m < 60) snprintf(buf, len, "%.0fm", m);
    else snprintf(buf, len, "%.0fh", std::min(999.0, std::floor(m / 60)));
    return buf;
}
const char* FmtAge(char* buf, size_t len, double s) {
    if (IsNull(s)) snprintf(buf, len, "--");
    else if (s < 120) snprintf(buf, len, "%.0f s", JsRound(s) + 0.0);
    else if (s < 7200) snprintf(buf, len, "%.0f min", JsRound(s / 60) + 0.0);
    else if (s < 172800) snprintf(buf, len, "%.0f h", JsRound(s / 3600) + 0.0);
    else snprintf(buf, len, "%.0f d", JsRound(s / 86400) + 0.0);
    return buf;
}
const char* FmtUptime(char* buf, size_t len, double s) {
    if (IsNull(s)) { snprintf(buf, len, "--"); return buf; }
    const int d = (int)std::floor(s / 86400), h = (int)std::floor(JsMod(s, 86400) / 3600),
              m = (int)std::floor(JsMod(s, 3600) / 60);
    if (d) snprintf(buf, len, "%d d %d h", d, h);
    else if (h) snprintf(buf, len, "%d h %d min", h, m);
    else snprintf(buf, len, "%d min", m);
    return buf;
}
int ClockPos(double brg, double trk) {
    const double rel = JsMod(JsMod(brg - (IsNull(trk) ? 0 : trk), 360) + 360, 360);
    const int h = (int)JsMod(JsRound(rel / 30), 12);
    return h == 0 ? 12 : h;
}
static void TrimCopy(char* out, size_t len, const char* s) {
    while (*s == ' ') s++;
    size_t L = std::strlen(s);
    while (L && s[L - 1] == ' ') L--;
    snprintf(out, len, "%.*s", (int)L, s);
}
const char* CallsignOf(char* buf, size_t len, const UiTraffic& t) {
    TrimCopy(buf, len, t.callsign);
    if (buf[0]) return buf;
    TrimCopy(buf, len, t.reg);
    if (buf[0]) return buf;
    size_t o = 0;
    bool removed = false;
    for (const char* p = t.hex; *p && o + 1 < len; p++) {
        if (*p == '~' && !removed) { removed = true; continue; }  // "~" marks a TIS-B id: internal
        buf[o++] = (char)std::toupper((unsigned char)*p);
    }
    buf[o] = 0;
    return buf;
}

// ---- history ---------------------------------------------------------------------------------------------
void History::Add(double t, const double* sample, uint8_t mask) {
    if (have_last_t_ && (t < last_t_ - 1 || t > last_t_ + bucket_s_ * keep_)) n_ = 0;  // scrubbed
    have_last_t_ = true;
    last_t_ = t;
    mask_ = mask;
    const double b = std::floor(t / bucket_s_);
    if (n_ && rows_[n_ - 1].b == b) {
        HistRow& last = rows_[n_ - 1];
        for (int k = 0; k < kNumHistKeys; k++)
            if (mask & (1 << k)) last.max[k] = std::max(last.max[k], sample[k]);
        last.n += 1;
        for (int k = 0; k < kNumHistKeys; k++)
            if (mask & (1 << k)) last.sum[k] += sample[k];
    } else {
        if (n_ == keep_) {  // shift
            for (int i = 1; i < n_; i++) rows_[i - 1] = rows_[i];
            n_--;
        }
        HistRow& r = rows_[n_++];
        r = HistRow();
        r.b = b;
        r.t = t;
        r.n = 1;
        for (int k = 0; k < kNumHistKeys; k++)
            if (mask & (1 << k)) r.max[k] = r.sum[k] = sample[k];
    }
}
int History::Series(HistKey k, bool use_max, double* out) const {
    for (int i = 0; i < n_; i++) out[i] = use_max ? rows_[i].max[k] : rows_[i].sum[k] / rows_[i].n;
    return n_;
}
int History::SpanMin() const { return n_ ? (int)JsRound(((n_ - 1) * bucket_s_) / 60) : 0; }
void History::Restore(const HistRow* rows, int n, bool have_last_t, double last_t, uint8_t mask) {
    n_ = std::min(n, keep_);
    for (int i = 0; i < n_; i++) rows_[i] = rows[i];
    have_last_t_ = have_last_t;
    last_t_ = last_t;
    mask_ = mask;
}

bool Memory::IsSilenced(const char* id) const {
    for (int i = 0; i < num_silenced; i++)
        if (!std::strcmp(silenced[i], id)) return true;
    return false;
}
void Memory::Silence(const char* id) {
    if (IsSilenced(id) || num_silenced >= kMaxSilenced) return;
    snprintf(silenced[num_silenced++], sizeof silenced[0], "%s", id);
}

// ---- traffic geometry ----------------------------------------------------------------------------------
static double AltOf(double baro, double gnss) { return IsNull(baro) ? gnss : baro; }
static double RelOf(const UiFrame& fr, const UiTraffic& t) {
    if (!IsNull(t.rel_alt_ft)) return t.rel_alt_ft;
    const double o = AltOf(fr.ownship.baro_alt_ft, fr.ownship.gnss_alt_ft);
    const double a = AltOf(t.baro_alt_ft, t.gnss_alt_ft);
    return !IsNull(o) && !IsNull(a) ? a - o : kNull;
}
static double Or0(double v) { return IsNull(v) || v == 0 ? 0 : v; }  // (v || 0)
// Closest point of approach (flat earth, straight tracks): false when not converging.
static bool Cpa(const UiFrame& fr, double n, double e, const UiTraffic& t, double* s_out, double* nm_out) {
    const auto& o = fr.ownship;
    const double vo0 = Or0(o.gs_kts) * std::cos(Or0(o.track_deg) * kPi / 180);
    const double vo1 = Or0(o.gs_kts) * std::sin(Or0(o.track_deg) * kPi / 180);
    const double vt0 = Or0(t.speed_kts) * std::cos(Or0(t.direction_deg) * kPi / 180);
    const double vt1 = Or0(t.speed_kts) * std::sin(Or0(t.direction_deg) * kPi / 180);
    const double dv0 = vt0 - vo0, dv1 = vt1 - vo1;
    const double dv2 = dv0 * dv0 + dv1 * dv1;
    if (dv2 < 1) return false;
    const double tc = -(n * dv0 + e * dv1) / dv2;  // hours
    if (tc <= 0) return false;
    const double dn = n + dv0 * tc, de = e + dv1 * tc;
    *s_out = tc * 3600;
    *nm_out = JsHypot(dn, de);
    return true;
}

void TrafficOf(const UiFrame& fr, const Settings& settings, UiWork& work, TrafficSet& T) {
    const auto& o = fr.ownship;
    const bool fixed = fr.fixed;
    const bool own_air = !fixed && o.valid && !o.on_ground && (IsNull(o.gs_kts) ? 0 : o.gs_kts) > 40;
    const char* ab = settings.Value(kSetAltband);
    const double band = !std::strcmp(ab, "+-2000FT") ? 2000 : !std::strcmp(ab, "+-5000FT") ? 5000 : kNull;
    T.all = work.all;
    T.positioned = work.positioned;
    T.alerts = work.alerts;
    T.num_all = T.num_positioned = T.num_alerts = 0;
    T.hidden_band = 0;
    T.own_air = own_air;
    for (int i = 0; i < fr.num_traffic; i++) {
        const UiTraffic& t = fr.traffic[i];
        const double rel = fixed ? kNull : RelOf(fr, t);
        double n = kNull, e = kNull, dist = t.dist_nm, brg = t.brg_deg;
        if (o.valid && !IsNull(t.lat_deg) && !IsNull(o.lat_deg)) {
            const double k = std::cos((o.lat_deg * kPi) / 180);
            n = (t.lat_deg - o.lat_deg) * 60;
            e = (t.lon_deg - o.lon_deg) * 60 * k;
            dist = JsHypot(n, e);
            brg = JsMod((std::atan2(e, n) * 180) / kPi + 360, 360);
        }
        if (!IsNull(band) && !IsNull(rel) && std::fabs(rel) > band) { T.hidden_band++; continue; }
        bool alert = false;
        if (own_air && t.airborne && !IsNull(n) && !IsNull(rel) && std::fabs(rel) <= 1000) {
            if (dist <= 0.5) alert = true;
            else {
                double cs, cnm;
                if (Cpa(fr, n, e, t, &cs, &cnm) && cs <= 30 && cnm <= 0.5) alert = true;
            }
        }
        TrafficItem& x = work.all[T.num_all++];
        x.t = &t;
        x.n = n; x.e = e; x.dist = dist; x.brg = brg; x.rel = rel;
        x.trend = IsNull(t.vrate_fpm) ? 0 : t.vrate_fpm > 500 ? 1 : t.vrate_fpm < -500 ? -1 : 0;
        x.alert = alert;
        x.has_pos = !IsNull(n);
    }
    std::stable_sort(work.all, work.all + T.num_all, [](const TrafficItem& a, const TrafficItem& b) {
        return (IsNull(a.dist) ? 1e9 : a.dist) < (IsNull(b.dist) ? 1e9 : b.dist);
    });
    T.nearest = -1;
    for (int i = 0; i < T.num_all; i++) {
        const TrafficItem& x = work.all[i];
        if (!x.has_pos) continue;
        T.positioned[T.num_positioned++] = i;
        if (T.nearest < 0 && (own_air ? x.t->airborne : true)) T.nearest = i;
        if (x.alert) T.alerts[T.num_alerts++] = i;
    }
}

// ---- the one derivation every screen uses ------------------------------------------------------------
static int FindUpd(const Memory& mem, const char* hex) {
    int lo = 0, hi = mem.num_last_upd - 1;
    while (lo <= hi) {
        const int mid = (lo + hi) / 2;
        const int c = std::strcmp(mem.last_upd[mid].hex, hex);
        if (!c) return mid;
        if (c < 0) lo = mid + 1; else hi = mid - 1;
    }
    return -1;
}

static void SetRow(Row& r, const char* word, Level lv) {
    snprintf(r.word, sizeof r.word, "%s", word);
    r.level = lv;
    r.short_[0] = 0;
}

static Alert& AddAlert(Derived& D, const char* id, Sev sev, AlertKind kind, bool sound) {
    Alert& a = D.alerts[D.num_alerts < kMaxAlerts ? D.num_alerts++ : kMaxAlerts - 1];
    a = Alert();
    snprintf(a.id, sizeof a.id, "%s", id);
    a.sev = sev;
    a.kind = kind;
    a.sound = sound;
    return a;
}

void Derive(const UiFrame& fr, Memory& mem, const Settings& settings, UiWork& work, Derived& D) {
    D = Derived();
    D.fr = &fr;
    const Mode mode = settings.mode();
    D.mode = mode;
    const bool fixed = fr.fixed;
    D.fixed = fixed;
    TrafficOf(fr, settings, work, D.T);
    const auto& tm = fr.traffic_metrics;
    const int n1090 = tm.num_mode_s_aircraft, n_uat = tm.num_uat_aircraft;
    const double t = fr.t_unix;
    mem.last_upd = work.last_upd;

    // memory: updated once per new frame (Render() may run several times on one frame)
    if (mem.last_frame_seq != fr.seq) {
        if (!IsNull(mem.last_t) && (t < mem.last_t - 1 || t > mem.last_t + 600)) {
            mem.efb_seen = false;
            mem.was_airborne = false;
            mem.num_last_upd = 0;
            mem.last_t = kNull;
        }
        const double dt = !IsNull(mem.last_t) ? std::max(1.0, std::min(60.0, t - mem.last_t)) : 1;
        if (t != mem.last_t) {
            if (fr.efb_gdl90_clients > 0) mem.efb_seen = true;
            if (fr.ownship.valid) {
                mem.last_pos_t = t;
                mem.was_airborne = !fr.ownship.on_ground && (IsNull(fr.ownship.gs_kts) ? 0 : fr.ownship.gs_kts) > 40;
            }
            int rep = 0, nn = 0;
            for (int i = 0; i < fr.num_traffic; i++) {
                const UiTraffic& a = fr.traffic[i];
                if (IsNull(a.lat_deg)) continue;
                const int j = FindUpd(mem, a.hex);
                if (j < 0 || mem.last_upd[j].ms != a.last_update_ms) rep++;
                if (nn < kUiMaxTraffic) {
                    snprintf(work.last_upd_tmp[nn].hex, sizeof work.last_upd_tmp[nn].hex, "%s", a.hex);
                    work.last_upd_tmp[nn++].ms = a.last_update_ms;
                }
            }
            std::sort(work.last_upd_tmp, work.last_upd_tmp + nn,
                      [](const UpdEntry& a, const UpdEntry& b) { return std::strcmp(a.hex, b.hex) < 0; });
            std::memcpy(work.last_upd, work.last_upd_tmp, sizeof(UpdEntry) * nn);
            mem.num_last_upd = nn;
            mem.pos_per_s = IsNull(mem.last_t) ? kNull : rep / dt;
            const double ps = IsNull(mem.pos_per_s) ? 0 : mem.pos_per_s;
            double s[kNumHistKeys] = {(double)fr.num_traffic, ps, (double)n1090, (double)n_uat,
                                      (double)fr.gnss.num_sats, (double)fr.battery.soc_pct};
            mem.hist.Add(t, s, (1 << kHAc) | (1 << kHPos) | (1 << kHA1090) | (1 << kHUat));
            mem.hist_fast.Add(t, s, 0x3F);
            double s24[kNumHistKeys] = {
                IsNull(tm.aircraft_per_min) ? (double)fr.num_traffic : tm.aircraft_per_min,
                !IsNull(tm.position_reports_per_min_proxy) ? tm.position_reports_per_min_proxy / 60 : ps, 0, 0, 0, 0};
            mem.hist24.Add(t, s24, (1 << kHAc) | (1 << kHPos));
            mem.last_t = t;
        }
        mem.last_frame_seq = fr.seq;
    }
    D.pos_reports = mem.pos_per_s;
    if (!IsNull(fr.system.rx_last_msg_age_s)) D.rx_age = fr.system.rx_last_msg_age_s;
    else if (fr.num_traffic) {
        double m = INFINITY;
        for (int i = 0; i < fr.num_traffic; i++) m = std::min(m, fr.traffic[i].age_s);
        D.rx_age = m;
    }
    if (fr.time_valid) Clock(D.clock, sizeof D.clock, t);
    else snprintf(D.clock, sizeof D.clock, "--:--");

    // GNSS
    const bool gs40 = (IsNull(fr.ownship.gs_kts) ? 0 : fr.ownship.gs_kts) > 40;
    const bool airborne_no_pos = !fixed && !fr.ownship.valid && (mem.was_airborne || (!fr.ownship.on_ground && gs40));
    Row& gnss = D.rows[1];
    if (fixed || fr.gnss.fix) SetRow(gnss, "OK", Level::kOk);
    else if (airborne_no_pos) SetRow(gnss, "LOST", Level::kWarning);
    else SetRow(gnss, "WAIT", Level::kCaution);
    // receivers (stale data = nothing heard for 60 s)
    const bool stale = !IsNull(D.rx_age) && D.rx_age > 60;
    D.stale = stale;
    auto rx = [&](Row& r, int n) {
        if (stale) SetRow(r, "LOST", Level::kCaution);
        else if (n > 0) SetRow(r, "OK", Level::kOk);
        else SetRow(r, "NONE", Level::kCaution);
    };
    rx(D.rows[2], n_uat);
    rx(D.rows[4], n1090);
    // 2.4G = Wi-Fi / EFB (C1-18 C)
    Row& wifi = D.rows[3];
    if (!std::strcmp(settings.Value(kSetWifi), "OFF")) SetRow(wifi, "OFF", Level::kOff);
    else if (mode == Mode::kFeeder) SetRow(wifi, fr.wifi.sta_has_ip ? "OK" : "--", fr.wifi.sta_has_ip ? Level::kOk : Level::kOff);
    else if (mode == Mode::kGround)
        SetRow(wifi, fr.efb_gdl90_clients > 0 || fr.wifi.sta_has_ip ? "OK" : "ON",
               fr.efb_gdl90_clients > 0 || fr.wifi.sta_has_ip ? Level::kOk : Level::kOff);
    else if (fr.efb_gdl90_clients > 0) SetRow(wifi, "EFB", Level::kOk);
    else if (mem.efb_seen) SetRow(wifi, "LOST", Level::kCaution);
    else SetRow(wifi, "WAIT", Level::kCaution);
    // power
    const auto& b = fr.battery;
    const bool ext = fr.power_source != PowerSource::kBattery;
    const double left = b.time_to_empty_min;
    char short_left[8] = "";
    ColumnTime(short_left, sizeof short_left, left);
    char pct[8];
    snprintf(pct, sizeof pct, "%d%%", b.soc_pct);
    Row& power = D.power;
    if (fr.power_source == PowerSource::kPoe) SetRow(power, "POE", Level::kOk);
    else if (ext) {
        SetRow(power, pct, Level::kOk);
        snprintf(power.short_, sizeof power.short_, "%s", b.soc_pct >= 100 ? "FULL" : "CHG");
    } else {
        const Level lv = b.soc_pct <= 10 ? (mode == Mode::kCockpit ? Level::kWarning : Level::kCaution)
                         : b.soc_pct <= 20 ? Level::kCaution : Level::kOk;
        SetRow(power, pct, lv);
        snprintf(power.short_, sizeof power.short_, "%s", short_left);
    }
    // network / feeds (feeder)
    D.net_up = fr.ethernet.has_ip || fr.wifi.sta_has_ip;
    char feeds_down[48] = "";
    D.num_feeds_down = 0;
    for (int i = 0; i < fr.num_feeds; i++) {
        if (fr.feeds[i].connected) continue;
        const size_t L = std::strlen(feeds_down);
        snprintf(feeds_down + L, sizeof feeds_down - L, "%s%s", D.num_feeds_down ? ", " : "", fr.feeds[i].name);
        D.num_feeds_down++;
    }
    // AUX (dark until a user setting gives it a meaning, C1-17 A)
    bool near_traffic = false;
    for (int k = 0; k < D.T.num_positioned; k++) {
        const TrafficItem& x = D.T.all[D.T.positioned[k]];
        if (x.t->airborne && !IsNull(x.dist) && x.dist <= 2 && !IsNull(x.rel) && std::fabs(x.rel) <= 1000) near_traffic = true;
    }
    Row& aux = D.rows[0];
    const char* auxs = settings.Value(kSetAux);
    if (!std::strcmp(auxs, "TRAFFIC")) {
        if (D.T.num_alerts) SetRow(aux, "TFC", Level::kWarning);
        else if (near_traffic) SetRow(aux, "NEAR", Level::kCaution);
        else SetRow(aux, "OK", Level::kOk);
    } else if (!std::strcmp(auxs, "POWER")) {
        SetRow(aux, power.level == Level::kOk ? "OK" : "LOW", power.level == Level::kOk ? Level::kOk : Level::kCaution);
    } else SetRow(aux, "--", Level::kOff);

    // alerts: Warning / Caution / Info (model §5), ordered as the simulator lists them
    char tmp[3][16];
    if (mode == Mode::kCockpit) {
        for (int k = 0; k < D.T.num_alerts; k++) {
            const TrafficItem& x = D.T.all[D.T.alerts[k]];
            char id[16];
            snprintf(id, sizeof id, "tfc:%s", x.t->hex);
            Alert& a = AddAlert(D, id, Sev::kWarning, AlertKind::kTraffic, !std::strcmp(settings.Value(kSetBuzzer), "ON"));
            a.item = D.T.alerts[k];
            snprintf(a.text, sizeof a.text, "TRAFFIC %s  %s NM  %d o'clock", RelAltTag(tmp[0], 16, x.rel),
                     FmtNm(tmp[1], 16, x.dist), ClockPos(x.brg, fr.ownship.track_deg));
        }
        if (gnss.level == Level::kWarning)
            snprintf(AddAlert(D, "gnss-lost", Sev::kWarning, AlertKind::kPosition, false).text, 64, "NO POSITION: GNSS lost");
        if (power.level == Level::kWarning)
            snprintf(AddAlert(D, "batt-crit", Sev::kWarning, AlertKind::kBattery, false).text, 64, "Battery %d%%: %s left",
                     b.soc_pct, FmtDur(tmp[0], 16, b.time_to_empty_min));
        if (gnss.level == Level::kCaution) snprintf(AddAlert(D, "gnss-wait", Sev::kCaution, AlertKind::kNone, false).text, 64, "No position yet");
        if (!std::strcmp(wifi.word, "LOST")) snprintf(AddAlert(D, "efb-lost", Sev::kCaution, AlertKind::kNone, false).text, 64, "EFB disconnected");
        if (!std::strcmp(wifi.word, "WAIT")) snprintf(AddAlert(D, "efb-wait", Sev::kCaution, AlertKind::kNone, false).text, 64, "No EFB connected");
    }
    if (mode == Mode::kFeeder) {
        if (!D.net_up) snprintf(AddAlert(D, "net-down", Sev::kWarning, AlertKind::kFeeder, false).text, 64, "Network down");
        else if (D.num_feeds_down)
            snprintf(AddAlert(D, "feed-down", Sev::kWarning, AlertKind::kFeeder, false).text, 64, "Feed down: %s", feeds_down);
    }
    if (stale) {
        Alert& a = AddAlert(D, "stale", mode == Mode::kFeeder ? Sev::kWarning : Sev::kCaution, AlertKind::kStale, false);
        if (D.rx_age < 300) snprintf(a.text, sizeof a.text, "No data for %.0f s", JsRound(D.rx_age));
        else snprintf(a.text, sizeof a.text, "No data for %.0f min", JsRound(D.rx_age / 60));
    }
    if (mode != Mode::kCockpit && power.level == Level::kCaution)
        snprintf(AddAlert(D, "batt-low", Sev::kCaution, AlertKind::kNone, false).text, 64, "Battery %d%%", b.soc_pct);
    if (mode == Mode::kCockpit && power.level == Level::kCaution)
        snprintf(AddAlert(D, "batt-low", Sev::kCaution, AlertKind::kNone, false).text, 64, "Battery %d%%: %s left", b.soc_pct,
                 FmtDur(tmp[0], 16, b.time_to_empty_min));
    if (!fr.system.sd_mounted) snprintf(AddAlert(D, "sd", Sev::kInfo, AlertKind::kNone, false).text, 64, "No SD card: no map");
    for (int i = 0; i < D.num_alerts; i++) {
        if (D.alerts[i].sev == Sev::kWarning && D.warning < 0) D.warning = i;
        if (D.alerts[i].sev == Sev::kCaution) D.num_cautions++;
    }
    // silenced alerts that cleared are forgotten, so the next occurrence sounds again
    for (int i = 0; i < mem.num_silenced;) {
        bool live = false;
        for (int k = 0; k < D.num_alerts; k++)
            if (!std::strcmp(D.alerts[k].id, mem.silenced[i])) live = true;
        if (live) { i++; continue; }
        for (int j = i + 1; j < mem.num_silenced; j++) std::memcpy(mem.silenced[j - 1], mem.silenced[j], sizeof mem.silenced[0]);
        mem.num_silenced--;
    }
    for (int i = 0; i < D.num_alerts; i++)
        if (D.alerts[i].sev == Sev::kWarning && D.alerts[i].sound && !mem.IsSilenced(D.alerts[i].id)) D.sounding = true;

    // feeder verdict
    if (mode == Mode::kFeeder) {
        Verdict& V = D.verdict;
        V.valid = true;
        if (!D.net_up) { V.ok = false; snprintf(V.word, sizeof V.word, "FAULT"); snprintf(V.what, sizeof V.what, "Network down"); }
        else if (D.num_feeds_down) { V.ok = false; snprintf(V.word, sizeof V.word, "FAULT"); snprintf(V.what, sizeof V.what, "Feed down: %s", feeds_down); }
        else if (stale || n1090 + n_uat == 0) { V.ok = false; snprintf(V.word, sizeof V.word, "FAULT"); snprintf(V.what, sizeof V.what, "No aircraft heard"); }
        else { V.ok = true; snprintf(V.word, sizeof V.word, "FEEDING"); snprintf(V.what, sizeof V.what, "%d feeds up", fr.num_feeds); }
    }
    D.ahrs_ok = fr.ahrs.valid;
}

// ---- LEDs ----------------------------------------------------------------------------------------------
LedState LedStateOf(const Derived& D, bool phase) {
    LedState L;
    auto col = [](Level lv) { return lv == Level::kOk ? LedColor::kGreen : (lv == Level::kCaution || lv == Level::kWarning) ? LedColor::kOrange : LedColor::kOff; };
    for (int i = 0; i < 5; i++)
        L.ports[i] = (i == 0 && D.rows[i].level == Level::kWarning) ? (phase ? LedColor::kOrange : LedColor::kOff) : col(D.rows[i].level);
    bool any_caution_row = false;
    for (int i = 0; i < 5; i++)
        if (D.rows[i].level == Level::kCaution) any_caution_row = true;
    L.worst = D.warning >= 0 ? Level::kWarning : (D.num_cautions || any_caution_row) ? Level::kCaution : Level::kOk;
    // C3-8 B: the four keys always show the overall state: green, orange for a Caution, red flash for a Warning
    const LedColor k = L.worst == Level::kWarning ? (phase ? LedColor::kRed : LedColor::kOff)
                       : L.worst == Level::kCaution ? LedColor::kOrange : LedColor::kGreen;
    for (int i = 0; i < 4; i++) L.buttons[i] = k;
    return L;
}

}  // namespace winglet_ui
