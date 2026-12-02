# Winglet key timing per screen and the live attitude page (t-0572)

## Why map -> status was slow and status -> map fast (t-0560 firmware)

t-0560 made a key act on its debounced **press edge** only when it has **no long-press meaning** on the current
screen (`Shell::HasLongMeaning`). A key that has one had to wait for the **release** (a short press) or 800 ms (a
long press), because the firmware could not know at the press which of the two it would be:

* OK on a **home** screen (Traffic map in cockpit mode, Summary in ground mode, Feeder) has a long meaning (hold =
  Options). So OK on the map (map -> Status) fired at the release: contact -> push = hold time + release debounce
  (25 ms) + draw + push, 150-300 ms for an ordinary 100-250 ms press. On a real button you also feel it because
  nothing happens until the finger lifts.
* OK on **Status** has no long meaning (Status -> map), so it fired at the press edge: debounce + draw + push,
  about 57-64 ms on board 2 (t-0560).
* **Back** has a long meaning (hold = Menu) on every screen except the Menu, so every Back step (Status -> map,
  page -> Menu, map -> Menu) was release-based too.

## Screen x key table

Fires: **P** = press edge, **R** = release (short) / 800 ms (long). t-0560 column = before, t-0572 = now
(PREEMPT ON). Up / Down never have a long meaning and were already press-edge in t-0560.

| screen | Up / Down | OK (short) | OK long | Back (short) | Back long |
|---|---|---|---|---|---|
| Traffic (cockpit home) | range, P / P | Status: R -> **P** | Options | Menu: R -> **P** | Menu |
| Status | - | Traffic map, P / P | - | Back: R -> **P** | Menu |
| Ground summary (home) | - | Aircraft list: R -> **P** | Options | Menu: R -> **P** | Menu |
| Aircraft list | select, P / P | card, P / P | - | Back: R -> **P** | Menu |
| Aircraft card | next / prev, P / P | - | - | Back / list: R -> **P** | Menu |
| Feeder (home) | - | Info: R -> **P** | Options | Menu: R -> **P** | Menu |
| Feeder info | - | - | - | Back: R -> **P** | Menu |
| Menu | select, P / P | open page, P / P | - | Back, P / P | (none) |
| Settings, Options | select, P / P | change + save, P / P (never pre-empted: no long meaning) | - | Back: R -> **P** | Menu |
| Diagnostics | page, P / P | GNSS detail: R -> **P** (only when GNSS detail is offered; else nothing) | GNSS options | detail off / Back: R -> **P** | Menu |
| Attitude | - | - | - | Back: R -> **P** | Menu |
| GNSS options / clear / result | select, P / P | open / confirm, P / P (never pre-empted) | - | Back: R -> **P** | Menu |

Contact -> push on an idle panel (board 2, t-0560 timings: debounce 25 ms, draw 25-35 ms, push 6 ms):

* press edge: ~57-64 ms (debounce + one loop pass + draw + push), independent of how long the key is held;
* release: hold time + 25 ms + draw + push, 150-300 ms for a normal press, unbounded for a slow one;
* long press: 800 ms + draw + push (by definition).

Measured per transition on board 2 with this image: see "Hardware results" below (KEYLAT "by transition").

## The fix: press edge for every key, a completed hold replaces the result

`Shell::OnKeys(..., preempt = true)` (default; `AT+WINGLET_TEST=EPD,PREEMPT,OFF` = t-0560): a key with a long meaning
acts on its press edge like any other key. Before acting, the Shell saves the navigation / view state (screen, stack,
depth, the selections, GNSS detail, range); `ButtonDebouncer::SuppressShort` makes its release do nothing. If the
hold reaches 800 ms the saved state is restored and the long action runs, so the end result is exactly the t-0560
one (host test: 3 UI modes x 9 key sequences, end screen and pixels identical with and without pre-emption).

What the owner sees on a hold: the short result appears at the press (e.g. Status), then at 800 ms the long one
(Options over the map). That is one extra partial during a hold; holds are rare and the short result is the more
frequent intent. It is only safe because every short action of a key with a long meaning is navigation or view
state; a settings change or device action (Settings OK, GNSS clear OK) never has a long meaning and is never
pre-empted (`Shell::CanPreempt`). Restoring depth / list selection is defensive: no long action of today's screens
depends on them (mutation testing shows those two restores are not observable), but a future one could.

## Live attitude page

t-0560 page: the frame was rebuilt every 200 ms (`ScreenManager::kUpdateMs`), the attitude pushed at most ~1 Hz
(`RefreshPolicy::kMinRefreshIntervalMs`) plus a settle pass 1.2 s after each push, and the quiet window held data
frames while keys were active. Sample-to-push age: up to 200 ms (frame build) + up to the loop wait.

Now (`EPD,ATT,LIVE,ON`, default) while the attitude page is shown:

* back-to-back OTP partials whenever the panel is idle: no content cap, no settle pass, no quiet hold
  (`RefreshPolicy::set_live`);
* the newest fused sample is copied into the frame right before each draw (`ScreenManager::RefreshAhrs`; fusion runs
  earlier in the same loop pass), so the push shows a sample a few ms old plus the draw time;
* steady fallback (`LiveAttitude`): a frame is due when pitch or roll moved >= 0.5 deg or heading >= 1 deg since the
  pushed one, otherwise once a second; an identical picture is never pushed. `EPD,ATT,STEADY,<cdeg>` (0 = always);
* ghost-clearing full every 150 live partials (`EPD,ATT,PERFULL`; 25 would flash every ~10 s at 2.5 fps); live
  partials also count toward the normal periodic full, so leaving the page after a long stay owes the usual cleanup
  (run once the keys have been idle, CLEANIDLE);
* a key stomps a running live partial with a controller reset (`EPD,ATT,KEYABORT,ON`, default; RST measured on
  board 2 in t-0569: BUSY low in ~3 ms, re-init 6 ms, the next partial normal). Without it a key on this page waits
  up to one partial (365 ms) because the panel is never idle;
* `EPD,ATT,FORCE,ON`: push even identical frames (cadence measurement on a static bench).

Sample-to-glass = sample->push age (~30-40 ms) + the waveform (the change develops over the 365 ms partial), so
~0.4 s at the end of the waveform, versus up to 200 + 1000 + 365 ms before.

### Register LUT for attitude frames only (`EPD,ATT,LUT,FAST5[,frames]`, default OFF)

The driver's t-0531 register LUTs could cut a partial to an estimated ~150-250 ms BUSY (FAST5), i.e. ~4-5 fps.
Not enabled by default, because (EPD_PARTIAL_SPEED.md, t-0531):

* not temperature compensated (the OTP partial picks its waveform by the sensed temperature; a cockpit is cold to
  hot), so contrast and ghosting change with temperature, worst in the cold;
* the shortened / reinforced waveforms are not DC-balanced like the OTP ones: DC build-up and image retention over
  hours of a moving horizon;
* more ghosting between fulls, which on the attitude page (lines that move every frame) is the most visible;
* every switch on and off the page re-stages the panel with a full (1.7 s flash), and the RST key abort is not
  available on the register-LUT path (`AbortForKey` refuses it).

Recommendation: keep OTP; judge FAST5 only by eye on the owner's panel with a cold test and the periodic full kept.

### Power and wear

Back-to-back partials keep the booster cycling ~2.5 times a second while the page is shown (each partial ~365 ms at
the panel's partial-update current). The steady fallback makes a still aircraft cost 1 partial/s (identical pictures
not at all); the ghost-clearing full every 150 partials (~1 min of motion). The page is the backup attitude page,
shown when needed, not the default home.

### Other values that could update faster or slower (not changed)

* Faster: traffic map aircraft positions and the closest-traffic distance / relative altitude (1 Hz cap; a closing
  aircraft at 200 kt moves ~100 m/s); Status GNSS fix / satellites right after a fix change; the warning banner
  (already urgent).
* Slower: battery %, temperature / pressure / CO, SD state, Wi-Fi state, aircraft counts on the menu and ground
  summary (change slowly; each change costs a partial + settle on an otherwise static screen); the diagnostics
  pages' uptime / counters (should tick at most every few seconds).

## Hardware results (board 2)

(filled in below)
