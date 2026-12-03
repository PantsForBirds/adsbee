#pragma once
// ADSBee Winglet AHRS: "turning without GNSS" validity rule (t-0579), header-only so the host test
// (epd/gui/tools/test_turn_gate.cpp) runs the same code as SensorFusion.
//
// Without GNSS the turn (centripetal) acceleration cannot be removed, so in a sustained turn the accelerometer
// correction slowly levels the attitude: the attitude is then reported invalid (GDL90 attitude-valid bit, attitude page).
//   OLD (t-0270..t-0577): |turn rate| > rate_dps for more than old_s. A hand-held or bench unit indoors (no GNSS fix)
//       yaws back and forth above 0.6 deg/s practically all the time, so the attitude was invalid most of the time.
//   NEW (default): a SUSTAINED turn one way. The heading change about the vertical is integrated with a leak (tau_s) and
//       the rule fires while it is beyond heading_deg AND the unit has turned that way above rate_dps for one_way_s. The levelling
//       error is bounded by the bank, which grows with the turn rate: a standard-rate turn (3 deg/s) fires after ~8 s, 1.5 deg/s after ~18 s;
//       back-and-forth wobble and a gyro bias residue below the rate limit (0.6 deg/s x 30 s = 18 deg) do not. A deliberate one-way yaw of more
//       than 20 deg (turning the unit round by hand) still fires, as it does with OLD.
#include <cmath>

struct UnaidedTurnGate {
    struct Params {
        float rate_dps = 0.6f;     // unaided_turn_dps
        float old_s = 4.f;         // unaided_turn_s (OLD rule)
        float heading_deg = 20.f;  // unaided_turn_heading_deg (NEW rule)
        float tau_s = 30.f;        // unaided_turn_tau_s (NEW rule)
        float one_way_s = 2.f;     // NEW rule: and turning the same way above rate_dps for at least this long
    };
    bool old_rule = false;
    float heading_deg = 0.f;  // leaky one-way heading change (NEW)
    float time_s = 0.f;       // OLD: time above the rate; NEW: time turning the same way above the rate
    int dir = 0;

    // turn_dps: low-passed turn rate about the vertical; returns true while the rule fires.
    bool Step(const Params& p, float turn_dps, bool gnss_valid, float dt) {
        const bool turning = std::fabs(turn_dps) > p.rate_dps;
        const float leak = dt < p.tau_s ? dt / p.tau_s : 1.f;
        heading_deg = gnss_valid ? 0.f : heading_deg * (1.f - leak) + turn_dps * dt;
        bool fire;
        if (old_rule) {
            time_s = (!gnss_valid && turning) ? time_s + dt : 0.f;
            fire = time_s > p.old_s;
        } else {
            const int d = (!gnss_valid && turning) ? (turn_dps > 0.f ? 1 : -1) : 0;
            time_s = (d != 0 && d == dir) ? time_s + dt : 0.f;
            dir = d;
            fire = d != 0 && time_s >= p.one_way_s && turn_dps * heading_deg > 0.f &&
                   std::fabs(heading_deg) >= p.heading_deg;
        }
        return fire;
    }
};
