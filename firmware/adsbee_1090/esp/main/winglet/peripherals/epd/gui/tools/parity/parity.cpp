// Parity harness for the Winglet UI port (t-0473): renders the simulator's states with the FIRMWARE's UI code on
// the host and compares them with the simulator, pixel for pixel.
//
//   fixtures: winglet-ui-sim tools/parity/export_fixtures.mjs (one directory per state: fixture.txt + expected.pbm)
//   build + run: ./run.sh <fixtures dir> <out dir> [state id prefix ...]   (see README.md)
//
// Per state it checks, in this order:
//   steps   the screen name and the four key hints after boot and after every key of the script (key paths)
//   leds    port and key LED colours in both flash phases
//   pixels  the framebuffer inside the state's compare regions (fixture "region" lines; 0 px is the target)
//   cuts    with --fit-gate (t-0480, the firmware twin of the simulator's tools/t0467/fit_gate.mjs): every Fit() cut
//           made while rendering the state is recorded through g_fit_cut_hook; a cut string that contains a digit, or a
//           cut without the marker (".."), FAILS. Use it on states.json and on states_worst.json (worst-case frames).
// and writes <out>/<id>.actual.pbm and <id>.diff.pbm (+ to_png.py makes PNGs). Exit 1 if a foundation state fails.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "canvas.hh"
#include "json_mini.hh"
#include "ui_shell.hh"

using namespace winglet_ui;

namespace {

// ---- fit gate: every cut Fit() makes while rendering ------------------------------------------------------------
struct Cut { std::string in, out, state; Role role; int max_w; };
std::vector<Cut> g_cuts;
std::string g_cur_state;
void OnCut(const char* in, const char* out, Role role, int max_w) { g_cuts.push_back({in, out, g_cur_state, role, max_w}); }

struct Step {
    int i;
    std::string screen;
    std::string hints[4][3];
    bool hint_on[4];
};
struct KeyStep {
    bool long_press;
    Key key;
};
struct Fixture {
    std::string id, owner;
    Settings settings;
    std::vector<std::string> mem_lines;  // parsed later into Memory
    std::vector<UiTraffic> traffic;
    UiFrame fr;
    std::vector<KeyStep> keys;
    std::vector<Step> steps;
    std::string leds_on_ports[5], leds_on_buttons[4], leds_off_ports[5], leds_off_buttons[4];
    std::vector<std::array<int, 4>> regions;
    std::vector<std::string> hist_lines;
};

std::vector<JVal> ParseAll(const char* p) {
    std::vector<JVal> out;
    JParser jp(p);
    while (*jp.rest()) {
        const char* before = jp.rest();
        out.push_back(jp.Parse());
        if (jp.rest() == before) break;
        const char* r = jp.rest();
        while (*r == ' ') r++;
        if (!*r) break;
        jp = JParser(r);
    }
    return out;
}

void CopyStr(char* dst, size_t n, const std::string& s) { snprintf(dst, n, "%s", s.c_str()); }

Key KeyOf(const std::string& s) {
    return s == "up" ? Key::kUp : s == "ok" ? Key::kOk : s == "down" ? Key::kDown : Key::kBack;
}

bool LoadFixture(const std::string& path, Fixture& F) {
    std::ifstream in(path);
    if (!in) return false;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string kind;
        ss >> kind;
        const std::string rest = line.substr(kind.size() + 1);
        if (kind == "state") F.id = JParser(rest.c_str()).Parse().s;
        else if (kind == "owner") F.owner = JParser(rest.c_str()).Parse().s;
        else if (kind == "set") {
            std::string name;
            ss >> name;
            const std::string v = JParser(rest.c_str() + name.size() + 1).Parse().s;
            for (int i = 0; i < kNumSettings; i++)
                if (name == kSettings[i].id)
                    for (int k = 0; k < kSettings[i].num_values; k++)
                        if (v == kSettings[i].values[k]) F.settings.v[i] = (uint8_t)k;
        } else if (kind == "mem") F.mem_lines.push_back(rest);
        else if (kind == "hist") F.hist_lines.push_back(rest);
        else if (kind == "frame") {
            std::string name;
            ss >> name;
            const JVal v = JParser(rest.c_str() + name.size() + 1).Parse();
            UiFrame& f = F.fr;
            const double n = v.Num();
            auto B = [&]() { return v.t == JVal::kBool ? v.b : false; };
            if (name == "t_unix") f.t_unix = n;
            else if (name == "fixed") f.fixed = B();
            else if (name == "ownship.valid") f.ownship.valid = B();
            else if (name == "ownship.lat_deg") f.ownship.lat_deg = n;
            else if (name == "ownship.lon_deg") f.ownship.lon_deg = n;
            else if (name == "ownship.baro_alt_ft") f.ownship.baro_alt_ft = n;
            else if (name == "ownship.gnss_alt_ft") f.ownship.gnss_alt_ft = n;
            else if (name == "ownship.track_deg") f.ownship.track_deg = n;
            else if (name == "ownship.gs_kts") f.ownship.gs_kts = n;
            else if (name == "ownship.on_ground") f.ownship.on_ground = B();
            else if (name == "ownship.nacp") f.ownship.nacp = n;
            else if (name == "ownship.nic") f.ownship.nic = n;
            else if (name == "gnss.fix") f.gnss.fix = B();
            else if (name == "gnss.num_sats") f.gnss.num_sats = (int)n;
            else if (name == "gnss.hdop") f.gnss.hdop = n;
            else if (name == "gnss_setting")
                f.gnss_diag.setting = v.s == "off"     ? UiFrame::GnssDiagFrame::Setting::kOff
                                      : v.s == "other" ? UiFrame::GnssDiagFrame::Setting::kOther
                                                       : UiFrame::GnssDiagFrame::Setting::kUblox;
            else if (name == "traffic_metrics.num_mode_s_aircraft") f.traffic_metrics.num_mode_s_aircraft = (int)n;
            else if (name == "traffic_metrics.num_uat_aircraft") f.traffic_metrics.num_uat_aircraft = (int)n;
            else if (name == "traffic_metrics.valid_extended_squitter_frames") f.traffic_metrics.valid_extended_squitter_frames = n;
            else if (name == "traffic_metrics.valid_uat_adsb_frames") f.traffic_metrics.valid_uat_adsb_frames = n;
            else if (name == "traffic_metrics.valid_uat_uplink_frames") f.traffic_metrics.valid_uat_uplink_frames = n;
            else if (name == "traffic_metrics.aircraft_per_min") f.traffic_metrics.aircraft_per_min = n;
            else if (name == "traffic_metrics.position_reports_per_min_proxy") f.traffic_metrics.position_reports_per_min_proxy = n;
            else if (name == "ahrs.valid") f.ahrs.valid = B();
            else if (name == "ahrs.pitch_deg") f.ahrs.pitch_deg = n;
            else if (name == "ahrs.roll_deg") f.ahrs.roll_deg = n;
            else if (name == "ahrs.heading_deg") f.ahrs.heading_deg = n;
            else if (name == "ahrs.turn_rate_dps") f.ahrs.turn_rate_dps = n;
            else if (name == "ahrs.g_load") f.ahrs.g_load = n;
            else if (name == "battery.soc_pct") f.battery.soc_pct = (int)n;
            else if (name == "battery.time_to_empty_min") f.battery.time_to_empty_min = n;
            else if (name == "battery.remaining_mah") f.battery.remaining_mah = n;
            else if (name == "battery.avg_current_ma") f.battery.avg_current_ma = n;
            else if (name == "battery.avg_power_mw") f.battery.avg_power_mw = n;
            else if (name == "charger.power_good") f.charger.power_good = B();
            else if (name == "charger.charge_status")
                f.charger.charge_status = v.s == "fast" ? ChargeStatus::kFast : v.s == "done" ? ChargeStatus::kDone : ChargeStatus::kNotCharging;
            else if (name == "power_source") f.power_source = v.s == "poe" ? PowerSource::kPoe : v.s == "usb" ? PowerSource::kUsb : PowerSource::kBattery;
            else if (name == "baro.pressure_hpa") f.baro.pressure_hpa = n;
            else if (name == "baro.temp_c") f.baro.temp_c = n;
            else if (name == "ambient_lux") f.ambient_lux = n;
            else if (name == "wifi.up") f.wifi.up = B();
            else if (name == "wifi.sta_has_ip") f.wifi.sta_has_ip = B();
            else if (name == "wifi.ip") CopyStr(f.wifi.ip, sizeof f.wifi.ip, v.s);
            else if (name == "ethernet.has_ip") f.ethernet.has_ip = B();
            else if (name == "ethernet.ip") CopyStr(f.ethernet.ip, sizeof f.ethernet.ip, v.s);
            else if (name == "efb_gdl90_clients") f.efb_gdl90_clients = (int)n;
            else if (name == "system.sd_mounted") f.system.sd_mounted = B();
            else if (name == "system.fw_version") CopyStr(f.system.fw_version, sizeof f.system.fw_version, v.s);
            else if (name == "system.board_rev") CopyStr(f.system.board_rev, sizeof f.system.board_rev, v.s);
            else if (name == "system.uptime_s") f.system.uptime_s = n;
            else if (name == "system.rx_last_msg_age_s") f.system.rx_last_msg_age_s = n;
            else fprintf(stderr, "%s: unknown frame field %s\n", path.c_str(), name.c_str());
        } else if (kind == "gnss_diag") {  // t-0512: the GnssDiag block, one UBX message per line (null = never received)
            std::string m;
            ss >> m;
            const JVal o = JParser(rest.c_str() + m.size() + 1).Parse();
            GnssDiag& d = F.fr.gnss_diag.d;
            F.fr.gnss_diag.valid = true;
            auto U = [&](const char* k) { return o[k].Num(); };
            auto On = [&](GnssDiag::Msg msg) { d.present |= (uint16_t)(1u << msg); d.age_s[msg] = 0; };
            if (m == "head") {
                F.fr.gnss_diag.age_s = U("age_s");
                d.module_present = (uint8_t)U("module_present");
                d.num_svs = (uint8_t)U("num_svs");
                d.full_output = (uint8_t)U("full_output");
                d.link_baudrate = (uint32_t)U("link_baudrate");
                d.assist_clear_id = (uint8_t)U("assist_clear_id");
                d.assist_clear_result = (uint8_t)U("assist_clear_result");
            } else if (o.IsNull()) {
                // never received: present bit stays off
            } else if (m == "pvt") {
                On(GnssDiag::kMsgNavPvt);
                d.pvt.fix_type = (uint8_t)U("fix_type"); d.pvt.flags = (uint8_t)U("flags"); d.pvt.flags2 = (uint8_t)U("flags2");
                d.pvt.num_sv = (uint8_t)U("num_sv"); d.pvt.h_acc_mm = (uint32_t)U("h_acc_mm"); d.pvt.v_acc_mm = (uint32_t)U("v_acc_mm");
                d.pvt.s_acc_mmps = (uint32_t)U("s_acc_mmps"); d.pvt.p_dop_cent = (uint16_t)U("p_dop_cent"); d.pvt.valid = (uint8_t)U("valid");
                d.pvt.t_acc_ns = (uint32_t)U("t_acc_ns"); d.pvt.lat_1e7 = (int32_t)U("lat_1e7"); d.pvt.lon_1e7 = (int32_t)U("lon_1e7");
                d.pvt.hmsl_mm = (int32_t)U("hmsl_mm"); d.pvt.hour = (uint8_t)U("hour"); d.pvt.min = (uint8_t)U("min"); d.pvt.sec = (uint8_t)U("sec");
                d.pvt.head_acc_1e5 = (uint32_t)U("head_acc_1e5"); d.pvt.g_speed_mmps = (int32_t)U("g_speed_mmps");
            } else if (m == "dop") {
                On(GnssDiag::kMsgNavDop);
                d.dop.g = (uint16_t)U("g"); d.dop.p = (uint16_t)U("p"); d.dop.t = (uint16_t)U("t"); d.dop.v = (uint16_t)U("v");
                d.dop.h = (uint16_t)U("h"); d.dop.n = (uint16_t)U("n"); d.dop.e = (uint16_t)U("e");
            } else if (m == "status") {
                On(GnssDiag::kMsgNavStatus);
                d.status.gps_fix = (uint8_t)U("gps_fix"); d.status.flags = (uint8_t)U("flags"); d.status.flags2 = (uint8_t)U("flags2");
                d.status.ttff_ms = (uint32_t)U("ttff_ms"); d.status.msss_ms = (uint32_t)U("msss_ms");
            } else if (m == "clock") {
                On(GnssDiag::kMsgNavClock);
                d.clock.bias_ns = (int32_t)U("bias_ns"); d.clock.drift_nsps = (int32_t)U("drift_nsps");
                d.clock.t_acc_ns = (uint32_t)U("t_acc_ns"); d.clock.f_acc_psps = (uint32_t)U("f_acc_psps");
            } else if (m == "rf") {
                On(GnssDiag::kMsgMonRf);
                d.rf.jamming_state = (uint8_t)U("jamming_state"); d.rf.ant_status = (uint8_t)U("ant_status"); d.rf.ant_power = (uint8_t)U("ant_power");
                d.rf.noise_per_ms = (uint16_t)U("noise_per_ms"); d.rf.agc_cnt = (uint16_t)U("agc_cnt"); d.rf.cw_suppression = (uint8_t)U("cw_suppression");
                d.rf.ofs_i = (int8_t)U("ofs_i"); d.rf.mag_i = (uint8_t)U("mag_i"); d.rf.ofs_q = (int8_t)U("ofs_q"); d.rf.mag_q = (uint8_t)U("mag_q");
            } else if (m == "sig") {
                On(GnssDiag::kMsgNavSig);
                d.sig.num_sigs = (uint8_t)U("num_sigs"); d.sig.num_tracked = (uint8_t)U("num_tracked"); d.sig.num_pr_used = (uint8_t)U("num_pr_used");
                d.sig.num_cr_used = (uint8_t)U("num_cr_used"); d.sig.num_do_used = (uint8_t)U("num_do_used"); d.sig.num_corr_used = (uint8_t)U("num_corr_used");
                d.sig.num_unhealthy = (uint8_t)U("num_unhealthy"); d.sig.corr_source = (uint8_t)U("corr_source"); d.sig.iono_model = (uint8_t)U("iono_model");
                d.sig.max_cno = (uint8_t)U("max_cno");
            } else if (m == "hw3") {
                On(GnssDiag::kMsgMonHw3);
                d.hw3.flags = (uint8_t)U("flags"); d.hw3.num_pins = (uint8_t)U("num_pins");
            } else if (m == "comms") {
                On(GnssDiag::kMsgMonComms);
                d.comms.tx_peak_usage_pct = (uint8_t)U("tx_peak_usage_pct"); d.comms.overrun_errs = (uint16_t)U("overrun_errs");
            } else if (m == "ver") {
                On(GnssDiag::kMsgMonVer);
                CopyStr(d.ver.sw, sizeof d.ver.sw, o["sw"].s); CopyStr(d.ver.hw, sizeof d.ver.hw, o["hw"].s);
                CopyStr(d.ver.fw, sizeof d.ver.fw, o["fw"].s); CopyStr(d.ver.prot, sizeof d.ver.prot, o["prot"].s);
                CopyStr(d.ver.mod, sizeof d.ver.mod, o["mod"].s); CopyStr(d.ver.gnss, sizeof d.ver.gnss, o["gnss"].s);
                CopyStr(d.ver.augment, sizeof d.ver.augment, o["augment"].s);
            } else {
                fprintf(stderr, "%s: unknown gnss_diag message %s\n", path.c_str(), m.c_str());
            }
        } else if (kind == "gnss_sat") {
            auto vs = ParseAll(rest.c_str());
            const int i = (int)vs[0].Num();
            const JVal& o = vs[1];
            GnssDiag& d = F.fr.gnss_diag.d;
            if (i >= 0 && i < GnssDiag::kMaxSats) {
                GnssDiag::Sat& x = d.sats[i];
                x.gnss_id = (uint8_t)o["gnss_id"].Num(); x.sv_id = (uint8_t)o["sv_id"].Num(); x.cno = (uint8_t)o["cno"].Num();
                x.elev_deg = (int8_t)o["elev_deg"].Num(); x.azim_deg = (int16_t)o["azim_deg"].Num(); x.flags = (uint32_t)o["flags"].Num();
                d.num_sats = (uint8_t)std::max<int>(d.num_sats, i + 1);
                d.present |= (uint16_t)(1u << GnssDiag::kMsgNavSat);
            }
        } else if (kind == "feed") {
            auto vs = ParseAll(rest.c_str());
            const int i = (int)vs[0].Num();
            if (i < kUiMaxFeeds) {
                CopyStr(F.fr.feeds[i].name, sizeof F.fr.feeds[i].name, vs[1].s);
                F.fr.feeds[i].connected = vs[2].b;
                F.fr.num_feeds = std::max(F.fr.num_feeds, i + 1);
            }
        } else if (kind == "traffic") {
            auto vs = ParseAll(rest.c_str());
            const JVal& o = vs[1];
            UiTraffic t;
            CopyStr(t.hex, sizeof t.hex, o["hex"].s);
            CopyStr(t.callsign, sizeof t.callsign, o["callsign"].s);
            CopyStr(t.reg, sizeof t.reg, o["reg"].s);
            CopyStr(t.type, sizeof t.type, o["type"].s);
            CopyStr(t.squawk, sizeof t.squawk, o["squawk"].s);
            t.src = o["src"].s == "uat" ? TrafficSrc::kUat : TrafficSrc::kModeS;
            t.lat_deg = o["lat_deg"].Num(); t.lon_deg = o["lon_deg"].Num();
            t.direction_deg = o["direction_deg"].Num();
            t.baro_alt_ft = o["baro_alt_ft"].Num(); t.gnss_alt_ft = o["gnss_alt_ft"].Num();
            t.speed_kts = o["speed_kts"].Num(); t.vrate_fpm = o["vrate_fpm"].Num();
            t.airborne = o["airborne"].b;
            t.age_s = o["age_s"].Num(); t.last_update_ms = o["last_update_ms"].Num();
            t.dist_nm = o["dist_nm"].Num(); t.brg_deg = o["brg_deg"].Num(); t.rel_alt_ft = o["rel_alt_ft"].Num();
            F.traffic.push_back(t);
        } else if (kind == "key") {
            auto vs = ParseAll(rest.c_str());
            F.keys.push_back({vs[0].s == "long", KeyOf(vs[1].s)});
        } else if (kind == "expect_step") {
            auto vs = ParseAll(rest.c_str());
            Step s;
            s.i = (int)vs[0].Num();
            s.screen = vs[1].s;
            for (int k = 0; k < 4; k++) {
                const JVal& h = vs[2].a[k];
                s.hint_on[k] = !h.IsNull();
                for (int j = 0; j < 3; j++) s.hints[k][j] = h.IsNull() ? "" : h.a[j].s;
            }
            F.steps.push_back(s);
        } else if (kind == "expect_leds") {
            auto vs = ParseAll(rest.c_str());
            const bool on = vs[0].b;
            for (int i = 0; i < 5; i++) (on ? F.leds_on_ports : F.leds_off_ports)[i] = vs[1].a[i].s;
            for (int i = 0; i < 4; i++) (on ? F.leds_on_buttons : F.leds_off_buttons)[i] = vs[2].a[i].s;
        } else if (kind == "region") {
            std::array<int, 4> r;
            ss >> r[0] >> r[1] >> r[2] >> r[3];
            F.regions.push_back(r);
        }
    }
    return true;
}

void RestoreMemory(const Fixture& F, Memory& mem) {
    std::vector<UpdEntry> upd;
    for (const auto& l : F.mem_lines) {
        std::istringstream ss(l);
        std::string name;
        ss >> name;
        auto vs = ParseAll(l.c_str() + name.size() + 1);
        if (name == "efb_seen") mem.efb_seen = vs[0].b;
        else if (name == "was_airborne") mem.was_airborne = vs[0].b;
        else if (name == "last_pos_t") mem.last_pos_t = vs[0].Num();
        else if (name == "last_t") mem.last_t = vs[0].Num();
        else if (name == "pos_per_s") mem.pos_per_s = vs[0].Num();
        else if (name == "silenced") mem.Silence(vs[0].s.c_str());
        else if (name == "upd") {
            UpdEntry e;
            snprintf(e.hex, sizeof e.hex, "%s", vs[0].s.c_str());
            e.ms = vs[1].Num();
            upd.push_back(e);
        }
    }
    std::sort(upd.begin(), upd.end(), [](const UpdEntry& a, const UpdEntry& b) { return strcmp(a.hex, b.hex) < 0; });
    for (size_t i = 0; i < upd.size() && i < (size_t)kUiMaxTraffic; i++) mem.last_upd[i] = upd[i];
    mem.num_last_upd = (int)std::min(upd.size(), (size_t)kUiMaxTraffic);
    static const char* kKeys[kNumHistKeys] = {"ac", "pos", "a1090", "uat", "sats", "batt"};
    History* hs[3] = {&mem.hist, &mem.hist_fast, &mem.hist24};
    const char* names[3] = {"hist", "hist_fast", "hist24"};
    for (int h = 0; h < 3; h++) {
        std::vector<HistRow> rows;
        double last_t = NAN;
        uint8_t mask = 0;
        for (const auto& l : F.hist_lines) {
            std::istringstream ss(l);
            std::string hn, what;
            ss >> hn >> what;
            if (hn != names[h]) continue;
            auto vs = ParseAll(l.c_str() + hn.size() + what.size() + 2);
            if (what == "last_t") last_t = vs[0].Num();
            else {
                const JVal& o = vs[0];
                HistRow r;
                r.b = o["b"].Num(); r.t = o["t"].Num(); r.n = o["n"].Num();
                for (int k = 0; k < kNumHistKeys; k++) {
                    if (o["max"].o.count(kKeys[k])) { mask |= (uint8_t)(1 << k); r.max[k] = o["max"][kKeys[k]].Num(); r.sum[k] = o["sum"][kKeys[k]].Num(); }
                }
                rows.push_back(r);
            }
        }
        hs[h]->Restore(rows.data(), (int)rows.size(), !std::isnan(last_t), last_t, mask);
    }
}

class FixedStore : public SettingsStore {
   public:
    explicit FixedStore(const Settings& s) : s_(s) {}
    bool Load(Settings& s) override { s = s_; return true; }
    void Save(const Settings&) override {}
   private:
    Settings s_;
};

bool InkAt(const Canvas& c, int x, int y) {
    // ROTATE_270: logical (x, y) -> panel (y, H_mem - x - 1); ink = bit 0
    const int mx = y, my = 264 - x - 1;
    const int wb = 22;  // 176 / 8
    return !(c.data()[my * wb + mx / 8] & (0x80 >> (mx % 8)));
}

bool ReadPbm(const std::string& p, std::vector<uint8_t>& px) {
    std::ifstream in(p, std::ios::binary);
    if (!in) return false;
    std::string magic;
    int w, h;
    in >> magic >> w >> h;
    in.get();
    std::vector<uint8_t> raw((w + 7) / 8 * h);
    in.read((char*)raw.data(), raw.size());
    px.assign(w * h, 0);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) px[y * w + x] = (raw[y * ((w + 7) / 8) + x / 8] >> (7 - x % 8)) & 1;
    return true;
}
void WritePbm(const std::string& p, const std::vector<uint8_t>& px) {
    std::ofstream out(p, std::ios::binary);
    out << "P4\n264 176\n";
    for (int y = 0; y < 176; y++)
        for (int b = 0; b < 33; b++) {
            uint8_t v = 0;
            for (int k = 0; k < 8; k++)
                if (px[y * 264 + b * 8 + k]) v |= 0x80 >> k;
            out.put((char)v);
        }
}

const char* LedName(LedColor c) {
    return c == LedColor::kGreen ? "green" : c == LedColor::kOrange ? "orange" : c == LedColor::kRed ? "red" : "off";
}

struct Result {
    std::string id, owner;
    int steps_bad = 0, steps = 0;
    int led_bad = 0;
    int px_diff = 0, px_out = 0, px_compared = 0;
    bool loaded = false;
    std::string first_step_err;
};

Result RunOne(const std::string& dir, const std::string& id, const std::string& out_dir, UiWork& work) {
    Result R;
    R.id = id;
    Fixture F;
    if (!LoadFixture(dir + "/" + id + "/fixture.txt", F)) return R;
    R.loaded = true;
    R.owner = F.owner;
    F.fr.traffic = F.traffic.data();
    F.fr.num_traffic = (int)F.traffic.size();
    F.fr.seq = 1;
    FixedStore store(F.settings);
    static Shell* shell_mem = nullptr;  // Shell is big (Memory histories): one per state, on the heap
    delete shell_mem;
    shell_mem = new Shell(work, &store);
    Shell& sh = *shell_mem;
    RestoreMemory(F, sh.state().mem);
    Canvas c(176, 264, kRotate270, kWhite);
    auto check_step = [&](int i) {
        for (const Step& s : F.steps) {
            if (s.i != i) continue;
            R.steps++;
            Hints h;
            sh.GetHints(h);
            const Hint* hs[4] = {&h.up, &h.ok, &h.down, &h.back};
            std::string err;
            if (s.screen != ScreenName(sh.Current())) err = "screen " + std::string(ScreenName(sh.Current())) + " != " + s.screen;
            for (int k = 0; k < 4 && err.empty(); k++) {
                if (s.hint_on[k] != hs[k]->on) err = "hint " + std::to_string(k) + " on/off";
                else if (s.hint_on[k] && (s.hints[k][0] != hs[k]->w || s.hints[k][1] != hs[k]->sub || s.hints[k][2] != hs[k]->hold))
                    err = "hint " + std::to_string(k) + " '" + hs[k]->w + "/" + hs[k]->sub + "/" + hs[k]->hold + "' != '" + s.hints[k][0] + "/" +
                          s.hints[k][1] + "/" + s.hints[k][2] + "'";
            }
            if (!err.empty()) {
                R.steps_bad++;
                if (R.first_step_err.empty()) R.first_step_err = "step " + std::to_string(i) + ": " + err;
            }
        }
    };
    sh.Render(c, F.fr);
    check_step(-1);
    for (size_t i = 0; i < F.keys.size(); i++) {
        sh.OnKey(F.keys[i].key, KeyEv::kPress);
        sh.OnKey(F.keys[i].key, F.keys[i].long_press ? KeyEv::kLong : KeyEv::kShort);
        sh.Render(c, F.fr);
        check_step((int)i);
    }
    for (int i = 0; i < 2; i++) sh.Render(c, F.fr);
    // LEDs
    for (int ph = 0; ph < 2; ph++) {
        const LedState L = sh.Leds(ph == 0);
        for (int i = 0; i < 5; i++)
            if ((ph == 0 ? F.leds_on_ports : F.leds_off_ports)[i] != LedName(L.ports[i])) R.led_bad++;
        for (int i = 0; i < 4; i++)
            if ((ph == 0 ? F.leds_on_buttons : F.leds_off_buttons)[i] != LedName(L.buttons[i])) R.led_bad++;
    }
    // pixels
    std::vector<uint8_t> exp, act(264 * 176), diff(264 * 176, 0), inreg(264 * 176, 0);
    ReadPbm(dir + "/" + id + "/expected.pbm", exp);
    for (auto& r : F.regions)
        for (int y = r[1]; y <= r[3]; y++)
            for (int x = r[0]; x <= r[2]; x++) inreg[y * 264 + x] = 1;
    for (int y = 0; y < 176; y++)
        for (int x = 0; x < 264; x++) {
            const int i = y * 264 + x;
            act[i] = InkAt(c, x, y);
            if (act[i] != exp[i]) {
                diff[i] = 1;
                if (inreg[i]) R.px_diff++;
                else R.px_out++;
            }
            if (inreg[i]) R.px_compared++;
        }
    WritePbm(out_dir + "/" + id + ".actual.pbm", act);
    WritePbm(out_dir + "/" + id + ".diff.pbm", diff);
    WritePbm(out_dir + "/" + id + ".expected.pbm", exp);
    return R;
}

}  // namespace

int main(int argc, char** argv) {
    bool fit_gate = false;
    if (argc > 1 && !strcmp(argv[1], "--fit-gate")) { fit_gate = true; argv++; argc--; }
    if (argc < 3) { fprintf(stderr, "usage: parity [--fit-gate] <fixtures dir> <out dir> [id prefix ...]\n"); return 2; }
    const std::string dir = argv[1], out = argv[2];
    if (fit_gate) g_fit_cut_hook = OnCut;
    std::ifstream man(dir + "/manifest.txt");
    std::string id;
    static UiWork work;  // ~60 KB scratch (PSRAM on the device)
    int foundation_fail = 0, n = 0, pass = 0;
    printf("%-34s %-10s %6s %5s %9s %8s  %s\n", "state", "owner", "steps", "leds", "px diff", "(outside)", "notes");
    while (std::getline(man, id)) {
        if (id.empty()) continue;
        bool want = argc == 3;
        for (int i = 3; i < argc; i++)
            if (id.rfind(argv[i], 0) == 0) want = true;
        if (!want) continue;
        g_cur_state = id;
        Result R = RunOne(dir, id, out, work);
        n++;
        const bool ok = R.loaded && !R.steps_bad && !R.led_bad && !R.px_diff;
        if (ok) pass++;
        if (!ok && R.owner == "foundation") foundation_fail++;
        printf("%-34s %-10s %3d/%-2d %5s %9d %8d  %s%s\n", id.c_str(), R.owner.c_str(), R.steps - R.steps_bad, R.steps,
               R.led_bad ? "BAD" : "ok", R.px_diff, R.px_out, ok ? "PASS" : (R.owner == "foundation" ? "FAIL" : "pending"),
               R.first_step_err.empty() ? "" : ("  " + R.first_step_err).c_str());
    }
    printf("%d states, %d pass; foundation failures: %d\n", n, pass, foundation_fail);
    int bad_cuts = 0;
    if (fit_gate) {
        static const char* kRole[] = {"xs", "s", "m", "l", "xl"};
        std::map<std::string, int> seen;  // distinct (in, role, width)
        for (const Cut& c : g_cuts) {
            const bool digit = std::any_of(c.in.begin(), c.in.end(), [](char ch) { return ch >= '0' && ch <= '9'; });
            const bool marked = c.out.size() >= 2 && c.out.compare(c.out.size() - 2, 2, kCutMark) == 0;
            const std::string key = c.in + "|" + kRole[(int)c.role] + "|" + std::to_string(c.max_w);
            if (seen[key]++) continue;
            const bool bad = digit || !marked;
            bad_cuts += bad;
            printf("%s cut [%s %dpx] \"%s\" -> \"%s\" (first in %s)\n", bad ? (digit ? "FAIL number" : "FAIL unmarked") : "marked text",
                   kRole[(int)c.role], c.max_w, c.in.c_str(), c.out.c_str(), c.state.c_str());
        }
        printf("fit gate: %zu cuts (%zu distinct), %d FAIL (a number cut or a cut without '%s')\n", g_cuts.size(), seen.size(), bad_cuts, kCutMark);
    }
    return (foundation_fail || bad_cuts) ? 1 : 0;
}
