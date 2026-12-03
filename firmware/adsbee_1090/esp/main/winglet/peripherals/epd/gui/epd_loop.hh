#ifndef EPD_LOOP_HH_
#define EPD_LOOP_HH_

#include <cstdint>

#include "key_latency.hh"
#include "ui_input.hh"

// The e-paper push step of the WingletApp loop (t-0580), moved out of winglet_app.cpp unchanged in behaviour so the
// host app-loop model (gui/tools/test_epd_loop.cpp) runs the SAME code as the firmware: which frame is drawn when,
// draw-ahead (key frames and live attitude frames), pushes, settle passes, the live attitude page's decision and the
// key abort of a running live partial. The caller has already applied the tuning to the RefreshPolicy, set_live() and
// LiveAttitude::threshold_cdeg, and handled e-paper recovery.
//
// H (the host) provides:
//   int Screen();  bool WarningUp();
//   uint32_t Draw(uint32_t* draw_us);        draw the current screen into the canvas, return its FNV hash
//   void RefreshAhrs();                      the newest attitude into the frame
//   double Pitch(); double Roll(); bool Valid(); int Tag();   the attitude in the frame (ScreenManager::ahrs_*)
//   uint32_t SampleMs(uint32_t now_ms);      time of the attitude sample in the frame
//   uint64_t FusedSampleUs();                the fusion's newest sample time (KEYLAT source rate)
//   bool FollowUpPending(); void PushFollowUp(); void PushFull(); void PushPartial(); void PushSettle();
//   bool AbortForKey(bool live);  uint32_t TypicalPartialMs();  uint32_t PushNowMs();
//   void StageDraw(); void StagePush();       health-monitor stage marks (may be empty)
namespace winglet_ui {

// Why a loop pass on the live attitude page started no push (t-0580, KEYLAT "attitude no-push passes").
enum class NoPush : uint8_t {
    kBusyRunning,   // the panel runs an update; no frame is waiting
    kBusyAhead,     // the panel runs an update; the next frame is drawn ahead and waits for its end
    kBusyAheadWait, // live draw-ahead not yet: before the running partial's last draw time
    kFollowUp,      // (idle) the second half of an inverse clean was pushed instead
    kSteady,        // (idle) attitude within the threshold of the one on the glass, before the 1 s fallback
    kSteadyFallback,// (idle) 1 s fallback passed but the change is under a quarter threshold
    kRest,          // (idle) the attitude is still (LiveAttitude::Still) and changed less than the rest threshold
    kInvalid,       // (idle) attitude not valid and the not-valid page unchanged
    kSame,          // (idle) drawn, but the picture is identical to the one on the glass
    kOther,         // (idle) Decide() said none for another reason
    kCount
};
inline const char* NoPushName(NoPush r) { return NoPushReasonName((int)r); }
// LiveAttitude::Due() is false: which rule held it (call only when Due() is false).
inline NoPush WhyNotDue(const LiveAttitude& la, double p, double r, bool valid, uint32_t now_ms, bool at_rest,
                        int page_tag) {
    (void)p;
    (void)r;
    if (page_tag != 0 || !valid) return NoPush::kInvalid;
    if (at_rest && la.have && la.threshold_cdeg > 0) return NoPush::kRest;
    return now_ms - la.pushed_ms < la.steady_ms ? NoPush::kSteady : NoPush::kSteadyFallback;
}

struct EpdLoopTuning {
    bool att_live = true;       // the live page is shown (ATT,LIVE ON, on the page, style FIX)
    bool att_ahead = true;      // ATT,AHEAD
    bool att_key_abort = true;  // ATT,KEYABORT
    bool abort_key = false;     // ABORTKEY
    bool abort_on = false;      // ABORT != OFF
};

class EpdLoop {
   public:
    RefreshKind epd_ahead = RefreshKind::kNone;   // key / urgent frame drawn ahead, pushed at idle
    RefreshKind live_ahead = RefreshKind::kNone;  // live attitude frame drawn ahead, pushed at idle
    bool running_key = false;       // the update running now (or last) was a key / urgent frame
    bool key_outstanding = false;   // a key frame was pushed and its BUSY end is not seen yet
    bool running_live = false;      // the update running now is a live attitude partial (a key may abort it)
    bool ahead_abort_tried = false; // EXPERIMENTAL abort already tried for the frame drawn ahead
    uint32_t live_push_ms = 0;
    uint32_t att_sample_ms = 0;     // time of the attitude sample drawn last
    uint64_t last_fused_us = 0;
    uint32_t att_draw_ms = 50;      // last attitude draw time (ms), for the draw-ahead start
    LiveAttitude live_att;

    // Recovery reset the controller: nothing drawn ahead survives.
    void OnRecover() {
        epd_ahead = RefreshKind::kNone;
        running_key = false;
    }

    // One loop pass. busy = the panel's BUSY now; on_att = the attitude page is the current screen.
    template <class H>
    void Step(H& h, RefreshPolicy& pol, KeyLatency& kl, const EpdLoopTuning& tu, uint32_t now_ms, bool busy,
              bool on_att) {
        const bool att_live = tu.att_live;
        if (!busy && key_outstanding) {
            kl.OnIdle(now_ms);  // the key frame is complete
            key_outstanding = false;
        }
        if (!att_live) live_ahead = RefreshKind::kNone;
        if (att_live) {
            // t-0577 instrument: new attitude samples reaching the UI loop, live / steady time
            const uint64_t fused_us = h.FusedSampleUs();
            if (fused_us != last_fused_us) {
                last_fused_us = fused_us;
                kl.OnSourceSample();
            }
            kl.OnLiveState(now_ms, live_att.Moving(now_ms));
        }
        NoPush why = NoPush::kOther;  // t-0580: why this pass on the live page started no push
        bool pushed = false;
        if (att_live && !busy && live_ahead == RefreshKind::kNone) {
            // the newest fused sample (fusion ran earlier in this loop pass), not the one of the last 200 ms frame;
            // not while a frame drawn ahead waits for its push (the frame, and its sample time, are that frame's)
            if (!RefreshLive(h, pol, now_ms)) why = last_why_;
        }
        if (!busy) running_live = false;
        bool decided_input = false;  // the last draw_and_decide() carried a key / urgent frame
        const auto draw_and_decide = [&]() {
            h.StageDraw();
            decided_input = pol.input_pending();
            if (decided_input) kl.OnDraw(now_ms);
            uint32_t draw_us = 0;
            const uint32_t hash = h.Draw(&draw_us);
            kl.OnDrawTime(h.Screen(), draw_us);
            if (on_att) att_draw_ms = (draw_us + 999) / 1000;
            h.StagePush();
            const RefreshKind kind = pol.Decide(hash, h.Screen(), now_ms, h.WarningUp());
            // the attitude in this frame is the one on the glass once it is pushed (t-0577)
            if (on_att && kind != RefreshKind::kNone) live_att.Drawn(h.Pitch(), h.Roll(), h.Valid(), h.Tag());
            return kind;
        };
        const auto push = [&](RefreshKind kind, bool key_frame, bool aborted = false) {
            if (kind == RefreshKind::kNone) return;
            pushed = true;
            running_key = key_frame;
            running_live = false;
            const uint32_t push_ms = h.PushNowMs();
            if (key_frame) {
                kl.OnPush(push_ms, aborted, h.Screen());
                key_outstanding = true;
            }
            if (on_att) {
                // the attitude on the glass from now (live or not: also a key / urgent frame of the page)
                const bool steady = !live_att.Pushed(push_ms);
                if (pol.last_was_live() && !key_frame) {
                    running_live = kind == RefreshKind::kPartial;
                    live_push_ms = push_ms;
                    kl.OnLivePush(push_ms, att_live ? att_sample_ms : push_ms, steady, live_att.pitch, live_att.roll);
                }
            }
            if (kind == RefreshKind::kFull) {
                h.PushFull();  // full OTP refresh + new partial base, non-blocking
            } else if (kind == RefreshKind::kPartial) {
                h.PushPartial();  // OTP partial against the previous frame, non-blocking
            } else if (kind == RefreshKind::kSettle) {
                h.PushSettle();  // re-drive the last change, non-blocking
            }
        };
        if (!busy && h.FollowUpPending()) {
            running_key = false;
            h.PushFollowUp();  // second half of an inverse clean (FULL,INV); a key frame drawn ahead waits for it
            why = NoPush::kFollowUp;
        } else if (!busy) {
            if (epd_ahead != RefreshKind::kNone) {
                push(epd_ahead, true);  // drawn ahead while the panel was busy
                epd_ahead = RefreshKind::kNone;
                live_ahead = RefreshKind::kNone;
            } else if (live_ahead != RefreshKind::kNone && att_live) {
                push(live_ahead, false);  // live attitude frame drawn in the end of the last partial (t-0572)
                live_ahead = RefreshKind::kNone;
            } else if (!pol.WantsFrame(h.Screen(), now_ms)) {
                // re-drive the last change, non-blocking; held while the keys are active (t-0560 quiet window)
                if (pol.TakeSettlePass(now_ms)) {
                    running_key = false;
                    h.PushSettle();
                    pushed = true;
                }
            } else {
                const RefreshKind kind = draw_and_decide();
                push(kind, decided_input);
                if (kind == RefreshKind::kNone) why = NoPush::kSame;
            }
        } else {
            why = (epd_ahead != RefreshKind::kNone || live_ahead != RefreshKind::kNone) ? NoPush::kBusyAhead
                                                                                        : NoPush::kBusyRunning;
            if (pol.input_pending()) {
                // Draw-ahead. A later key press while still busy redraws it; a full refresh owed by an earlier draw
                // stays.
                live_ahead = RefreshKind::kNone;  // the canvas is the key frame now
                const RefreshKind kind = draw_and_decide();
                if (epd_ahead != RefreshKind::kFull && (kind == RefreshKind::kFull || kind == RefreshKind::kPartial)) {
                    epd_ahead = kind;
                    ahead_abort_tried = false;
                }
            } else if (att_live && tu.att_ahead && running_live && live_ahead == RefreshKind::kNone &&
                       epd_ahead == RefreshKind::kNone) {
                // Live attitude draw-ahead (t-0572, ATT,AHEAD): start the next frame one draw time (+5 ms) before the
                // running partial is expected to end, so the push follows its end at once and the sample is no
                // older than with a draw after it. t-0577: retried every pass until the partial ends.
                const uint32_t typical_ms = h.TypicalPartialMs();
                if (now_ms - live_push_ms + att_draw_ms + 5 >= typical_ms) {
                    RefreshLive(h, pol, now_ms);
                    if (pol.WantsFrame(h.Screen(), now_ms)) {
                        const RefreshKind kind = draw_and_decide();
                        if (kind == RefreshKind::kPartial || kind == RefreshKind::kFull) {
                            live_ahead = kind;
                            why = NoPush::kBusyAhead;
                        } else {
                            why = NoPush::kSame;
                        }
                    } else if (!pol.live_due()) {
                        why = last_why_;
                    }
                } else {
                    why = NoPush::kBusyAheadWait;
                }
            }
            // EXPERIMENTAL abort-on-key (t-0560, EPD,ABORT): stomp a running non-key update with the key frame.
            // t-0572 (EPD,ATT,KEYABORT, default ON): a running live attitude partial is always stomped (RST).
            const bool live_abort = running_live && tu.att_key_abort;
            if (epd_ahead == RefreshKind::kPartial && !ahead_abort_tried &&
                (live_abort || ((!running_key || tu.abort_key) && tu.abort_on))) {
                ahead_abort_tried = true;
                if (h.AbortForKey(live_abort)) {
                    pol.NoteAbort();  // one cleanup once the keys are idle
                    push(epd_ahead, true, /*aborted=*/true);
                    epd_ahead = RefreshKind::kNone;
                }
            }
        }
        if (att_live && on_att && !pushed) kl.OnNoPush((int)why);
        if (att_live && on_att && pushed) kl.OnNoPush(-1);
    }

   private:
    NoPush last_why_ = NoPush::kOther;
    // The newest attitude into the frame and whether it is worth a frame against the attitude on the glass (t-0572,
    // t-0577). Returns the due flag; when not due, last_why_ says which rule held it.
    template <class H>
    bool RefreshLive(H& h, RefreshPolicy& pol, uint32_t now_ms) {
        h.RefreshAhrs();
        att_sample_ms = h.SampleMs(now_ms);
        const double p = h.Pitch(), r = h.Roll();
        const bool valid = h.Valid();
        // t-0580: still = the attitude itself stayed within 0.3 deg for 1.5 s (LiveAttitude::Still), not the AHRS
        // rest detector, which also holds during a slow hand tilt and made the page wait for 0.5 deg
        live_att.Track(p, r, valid, now_ms);
        const bool at_rest = live_att.Still(now_ms);
        const int tag = h.Tag();
        const bool due = live_att.Due(p, r, valid, now_ms, at_rest, tag);
        if (!due) last_why_ = WhyNotDue(live_att, p, r, valid, now_ms, at_rest, tag);
        pol.set_live_due(due);
        return due;
    }
};

}  // namespace winglet_ui

#endif  // EPD_LOOP_HH_
