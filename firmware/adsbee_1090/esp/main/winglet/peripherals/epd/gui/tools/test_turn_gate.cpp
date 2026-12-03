// Host test of the AHRS "turning without GNSS" validity rule (t-0579, ../../../unaided_turn_gate.hh): the OLD rule
// (rate above 0.6 deg/s for 4 s) against the NEW one (sustained one-way heading change), on synthetic turn-rate traces
// through the same 1 s low-pass as SensorFusion, at a 20 ms loop, with the 10 s invalid hold. Prints the invalid time.
#include <cmath>
#include <cstdio>
#include <functional>

#include "../../../unaided_turn_gate.hh"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

struct Run {
    double invalid_s = 0, first_fire_s = -1;
};

// yaw_dps(t): turn rate about the vertical; returns the invalid time and the first time the rule fired.
static Run Simulate(bool old_rule, double duration_s, const std::function<double(double)>& yaw_dps, bool gnss = false) {
    const UnaidedTurnGate::Params p;
    UnaidedTurnGate g;
    g.old_rule = old_rule;
    const double dt = 0.02, tau = 1.0, hold = 10.0;  // loop, turn_rate_tau_s, invalid_hold_s
    double lpf = 0, invalid_until = -1;
    Run r;
    for (double t = 0; t < duration_s; t += dt) {
        lpf += (1 - std::exp(-dt / tau)) * (yaw_dps(t) - lpf);
        if (g.Step(p, (float)lpf, gnss, (float)dt)) {
            if (r.first_fire_s < 0) r.first_fire_s = t;
            invalid_until = t + hold;
        }
        if (t < invalid_until) r.invalid_s += dt;
    }
    return r;
}

// a hand-held unit: yaw wobble of a few tens of degrees back and forth (two periods) plus a pseudo-random jitter
static double Hand(double t, double amp_deg) {
    const double w1 = 2 * M_PI / 3.1, w2 = 2 * M_PI / 1.3, w3 = 2 * M_PI / 7.7;
    return amp_deg * (w1 * std::cos(w1 * t) + 0.4 * w2 * std::cos(w2 * t + 1) + 0.6 * w3 * std::cos(w3 * t + 2)) +
           2.0 * std::sin(17.3 * t) * std::sin(3.1 * t);
}

int main() {
    const double T = 120;
    for (double amp : {5.0, 10.0, 15.0}) {
        const Run o = Simulate(true, T, [&](double t) { return Hand(t, amp); });
        const Run n = Simulate(false, T, [&](double t) { return Hand(t, amp); });
        printf("hand wobble +-%.0f deg: invalid OLD %.0f %% of %g s, NEW %.0f %%\n", amp, 100 * o.invalid_s / T, T,
               100 * n.invalid_s / T);
        CHECK(n.invalid_s == 0 && o.invalid_s == 0);  // back-and-forth wobble resets both rules
    }
    for (double rate : {3.0, 1.5, 1.0}) {
        const Run o = Simulate(true, 60, [&](double) { return rate; });
        const Run n = Simulate(false, 60, [&](double) { return rate; });
        printf("steady turn %.1f deg/s: fires OLD after %.1f s, NEW after %.1f s\n", rate, o.first_fire_s,
               n.first_fire_s);
        CHECK(n.first_fire_s > 0);
        CHECK(n.first_fire_s <= 2.0 * 20.0 / rate);  // 20 deg of heading, the 1 s low-pass and the 30 s leak
    }
    {
        // a standard-rate turn of 90 deg (30 s) then wings level: invalid during and 10 s after
        const Run n = Simulate(false, 60, [](double t) { return t < 30 ? 3.0 : 0.0; });
        printf("90 deg standard-rate turn: NEW invalid %.1f s from %.1f s\n", n.invalid_s, n.first_fire_s);
        CHECK(n.first_fire_s > 0 && n.first_fire_s < 10 && n.invalid_s > 30);
    }
    {
        // turning the unit round by hand: 45 deg one way over 6 s, then back over 6 s: both rules fire (a real turn)
        const auto f = [](double t) { return t < 6 ? 7.5 : t < 12 ? -7.5 : 0.0; };
        const Run o = Simulate(true, 40, f), n = Simulate(false, 40, f);
        printf("hand yaw 45 deg out and back: invalid OLD %.1f s, NEW %.1f s\n", o.invalid_s, n.invalid_s);
        CHECK(o.invalid_s > 10 && n.invalid_s > 10);
    }
    {
        // a slow hand yaw of 15 deg one way over 10 s (1.5 deg/s), back the same way: OLD fires, NEW does not
        const auto f = [](double t) { return t < 10 ? 1.5 : t < 20 ? -1.5 : 0.0; };
        const Run o = Simulate(true, 40, f), n = Simulate(false, 40, f);
        printf("slow hand yaw 15 deg out and back: invalid OLD %.1f s, NEW %.1f s\n", o.invalid_s, n.invalid_s);
        CHECK(o.invalid_s > 10 && n.invalid_s == 0);
    }
    {
        // a gyro bias residue of 0.65 deg/s (just above the 0.6 limit): OLD fires, NEW levels off at 19.5 deg
        const Run o = Simulate(true, T, [](double) { return 0.65; });
        const Run n = Simulate(false, T, [](double) { return 0.65; });
        printf("0.65 deg/s bias: invalid OLD %.0f s, NEW %.0f s\n", o.invalid_s, n.invalid_s);
        CHECK(o.invalid_s > 100 && n.invalid_s == 0);
    }
    {
        // with GNSS neither rule fires
        const Run o = Simulate(true, 60, [](double) { return 3.0; }, true);
        const Run n = Simulate(false, 60, [](double) { return 3.0; }, true);
        CHECK(o.invalid_s == 0 && n.invalid_s == 0);
    }
    if (failures) {
        printf("test_turn_gate: %d failure(s)\n", failures);
        return 1;
    }
    printf("test_turn_gate: all passed\n");
    return 0;
}
