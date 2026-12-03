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
* Measured on board 2 (t-0572, PREEMPT OFF = t-0560): a release-based short press with a 120 ms hold took **~427 ms**
  contact -> push, not ~170 ms: KEYLAT cause = "key". The press edge of such a key still produced a frame
  (`OnKey(kPress)` marks the UI dirty and `NoteInput()` pushes it, an unchanged picture) that occupied the panel for
  one partial (363 ms); the real frame at the release then waited for it. So the lag = hold + debounce + the rest of
  a useless partial. With pre-emption the press-edge frame IS the result.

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
* ghost-clearing full every 150 live partials (`EPD,ATT,PERFULL`; 25 would flash every ~9 s at 2.7 fps); live
  partials also count toward the normal periodic full, so leaving the page after a long stay owes the usual cleanup
  (run once the keys have been idle, CLEANIDLE);
* a key stomps a running live partial with a controller reset (`EPD,ATT,KEYABORT,ON`, default; RST measured on
  board 2 in t-0569: BUSY low in ~3 ms, re-init 6 ms, the next partial normal). Without it a key on this page waits
  up to one partial (365 ms) because the panel is never idle;
* `EPD,ATT,FORCE,ON`: push even identical frames (cadence measurement on a static bench).

Sample-to-glass = sample->push age (~60 ms with AHEAD) + the waveform (the change develops over the 365 ms partial),
~0.43 s at the end of the waveform, versus up to 200 + 1000 + 365 ms before. Below 0.4 s needs a faster attitude
draw (50 ms now) or a shorter waveform (register LUT, below).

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

Back-to-back partials keep the booster cycling ~2.7 times a second while the page is shown (each partial ~365 ms at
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

## Hardware results (board 2, UID E465687067474639, adsbee-ci-nuc-0, synthetic key injector, 2026-12-02/03)

Contact -> push (KEYLAT "by transition", n / mean / max ms), panel idle between keys (3.5 s spacing):

| transition | t-0560 (PREEMPT OFF) | t-0572 (PREEMPT ON) |
|---|---|---|
| traffic -> status (OK) | release 8 / 427 / 435 | press 8 / 45 / 47 |
| status -> traffic (Back) | release 8 / 417 / 421 | press 12 / 57 / 61 |
| traffic -> menu (Back) | release 8 / 427 / 431 | press 12 / 70 / 340 (one waited for a settle pass) |
| att -> menu (Back) | release 4 / 450 / 454 | press 4 / 56 / 82 |
| menu -> att (OK) / menu -> traffic (Back) / Up, Down | press 78-80 / 58 / 44-46 (unchanged) | same |
| hold Back on traffic / on status -> Menu | long 847 / 845 | long 845-847 (Status / map shown at the press first) |

Draw ms per screen (mean / max): traffic 29.5 / 31.9, status 18.0 / 20.1, menu 16.8 / 19.7, attitude 50 / 54.5.
Push (SPI + activation) ~6 ms; partial BUSY 362-366 ms.

Attitude page (40 s windows; push log + KEYLAT "attitude"):

| mode | frames / s | period ms | sample -> push ms |
|---|---|---|---|
| LIVE OFF (t-0560 page), static board | 17 content + 8 settle + 1 full in 38 s (<= 1 Hz) | 848-6856 | 200 ms frame build + draw |
| LIVE, static board (steady fallback) | 0.8-0.95 (identical pictures skipped) | 1050-1055 typical | 52-53 |
| LIVE + FORCE, AHEAD OFF | 2.37 | 417-425 | 51 / 57 |
| LIVE + FORCE, AHEAD ON (default) | **2.69** | 368-380 | 61 / 67 |

AHEAD (`EPD,ATT,AHEAD`, default ON): the next live frame is drawn (newest sample) one draw time + 5 ms before the
running partial is expected to end (mean partial BUSY), so the push follows its end at once: the draw no longer adds
to the period. Sample -> glass: the change starts ~60 ms after the sample and completes ~425 ms after it.

Keys on the busy live page (FORCE): KEYABORT ON: att -> menu Back 5 / 51 / 53 (RST abort 5/5 stopped, BUSY low in
2.8-3.5 ms, re-init 5.6-6.8 ms, the following key partial BUSY 363-366 ms); KEYABORT OFF: 5 / 281 / 313.

Static RAM (ESP32 1090 image, ram_diff vs 2d5af743): 0 B (Used stat D/IRAM 224270 B both). New state is in the
PSRAM-allocated WingletApp / Shell; the KEYLAT screen-number names are a const table (flash).

## t-0577: "the attitude page still looks ~1 Hz"

### What the code says (origin winglet/key-latency2)

* **Source**: the attitude comes from the ESP32 AHRS (`SensorFusion::UpdateAhrs`, Fusion library fed from the
  LSM6DSV FIFO, `GetAhrsStatus().sample_rate_hz`, nominally 120 Hz), run in every WingletApp loop pass before the UI;
  no RP2040 / GNSS source, no rounding. The output low-pass (`output_tau_s`) only touches slip / turn rate / G, not
  pitch or roll; the GNSS latency delay line only feeds the GNSS correction.
* **Path to the page**: `ScreenManager::RefreshAhrs` copies the fusion output into the `UiFrame` right before each
  live draw (also without FORCE); `Shell::Render` -> `Derive` keeps a pointer to that frame and `DrawAtt` reads
  `fr.ahrs` directly. Pitch is drawn at 2 px/deg, roll as a rotation (~0.9 px/deg at the ladder's edge).
* **Steady rule (t-0572)**: a frame was due when pitch or roll differed from the attitude **recorded at push time**
  by 0.5 deg, else after 1 s. Three flaws: (1) for a drawn-ahead frame that record is the frame after the 200 ms
  rebuild, not the drawn attitude; (2) the 1 s fallback pushes any pixel change, so a still board wandering
  +-0.2 deg refreshed ~17 times a minute; (3) the draw-ahead gave up after one check, so a frame not due at that
  instant waited for the idle panel plus a draw.
* **t-0572's 2.69 fps** was measured with `EPD,ATT,FORCE,ON` on a board that did not move: the panel cadence. The
  steady rule with real motion was never measured on hardware.
* **Host model of the app loop** (120 Hz samples, 200 ms frame rebuild, 50 ms draw, 363 ms partial, draw-ahead),
  distinct attitudes on the glass per second (`tools/test_ui_input.cpp` TestTiltingBoard):

| input | t-0572 rule | t-0577 rule |
|---|---|---|
| ramp 5 / 2 / 1 deg/s | 2.72 / 2.70 / 2.67 | 2.73 / 2.70 / 2.72 |
| ramp 0.5 deg/s | 1.82 | 2.20 |
| hand tilt 15 deg in 1.5 s, hold 2 s | 1.42 (all of the motion) | 1.42 |
| still board, +-0.2 deg wander | 17 pushes / min | 0 |

  So for a hand tilt of 1 deg/s or more the t-0572 rule already pushes at the panel rate: the decision logic is not
  a 1 Hz limit. What the owner sees has to be checked on the board itself with the instruments below. Likely
  contributors: tilts slower than ~1 deg/s; during a quick tilt only ~4 frames show (each a 363 ms waveform that
  itself takes most of the frame period to settle, so the motion reads as steps); a still board's 1 Hz refreshes
  looking like "the page updates once a second"; and the GS / ALT / TRK tapes, which change with the 1 Hz GNSS.

### What changed (t-0577)

* `LiveAttitude`: the base is the attitude **drawn** in the frame on the glass (`Drawn()` at draw time, committed by
  `Pushed()`); 0.2 deg on pitch or roll (heading is not drawn); the 1 s fallback needs 0.05 deg. While the AHRS rest
  detector says the board is still (`at_rest`: gyro < 2 deg/s for 1.5 s) only >= 0.5 deg is due and there is no
  fallback, so a still board keeps the panel quiet; motion clears `at_rest` at once.
* The draw-ahead is retried on every loop pass until the running partial ends.
* `AT+WINGLET_TEST=EPD,ATT,RAMP,<deg/s>` (0 = off, RAM only): the page shows pitch as a +-10 deg triangle at that
  rate and roll twice it, instead of the AHRS, for timing on the real panel without moving the board.
* KEYLAT `attitude distinct=N (x/s over T s shown: moving a s, steady b s); source n new samples/s seen by the UI
  loop, AHRS FIFO f Hz`: distinct attitudes on the glass (>= 0.05 deg apart), the time in the moving / steady
  states, and how many new attitude samples the UI loop saw per second.

### To measure on board 2 (when it is on adsbee-ci-nuc-0)

```
AT+WINGLET_TEST=EPD,DEFAULTS            # then open Menu -> Backup attitude
AT+WINGLET_TEST=EPD,ATT,RAMP,5
AT+WINGLET_TEST=KEYLAT,RESET            # wait 40 s
AT+WINGLET_TEST=KEYLAT                  # distinct/s, fps, sample->push, source rate
AT+WINGLET_TEST=EPD,ATT,RAMP,1          # again; then EPD,ATT,RAMP,0
```
By hand (owner): KEYLAT,RESET, tilt the board for 20 s, KEYLAT: `distinct x/s` and `moving` time show what the
panel did; `source n samples/s` shows whether the AHRS delivered fresh attitude to the UI.

## t-0579: "AHRS output ~1 Hz", "attitude invalid most of the time"

* `AT+WINGLET_TEST=AHRS,s` prints **one line per second by design** (each line's `sps` = FIFO samples in that
  second); the main loop, and so the display, is paused while it runs. Owner's run: 117-121 sps, sensor at full rate.
* `AT+WINGLET_TEST=AHRS,STATS[,RESET]` (new) reads the counters without stopping the main loop: FIFO samples/s,
  fusion steps/s (with samples), max gap and batch, FIFO level, SPI-lock locks / waits / timeouts / hold times per
  user (IMU, EPD), time not valid by reason and how often each reason (re)armed the hold, turn rate, one-way heading.
* Board 2 (flat on the NUC, still; 2026-12-03, image 57e491b5):

| phase | FIFO samples/s | fusion steps/s (with samples) | max gap / batch | EPD lock held max | IMU lock wait max | panel |
|---|---|---|---|---|---|---|
| home screen, idle | 117.3 | 227 (114) | 40 ms / 5 | 6.1 ms | 0.3 ms | - |
| attitude FORCE | 117.3 | 197 (102) | 61 ms / 8 | 5.9 ms | 5.6 ms | 2.69 fps |
| attitude RAMP,5 | 117.3 | 194 (101) | 60 ms / 7 | 7.4 ms | 5.6 ms | 2.67 distinct/s |
| attitude, still | 117.2 | 231 (117) | 11 ms / 1 | - | 0.4 ms | rest: no pushes |

  0 overruns during the runs (the 1 counted is from boot), 0 lock failures or timeouts: the e-paper holds the
  shared SPI lock only per burst (never across BUSY), so the IMU is not starved and every sample is fused.
* Validity (`IsAttitudeValid`, also the GDL90 0x4C / 0x65 attitude-valid bit): a 10 s hold, (re)armed by (a) no GNSS
  and the low-passed turn rate about the vertical above 0.6 deg/s for 4 s, or (b) Fusion's acceleration recovery.
  Unchanged since the Rev B AHRS (t-0270..t-0275). On the still board: valid 100 %. The owner's hand-held reason is
  read from the STATS line (`turn ... (n arms), recovery ... (m arms)`).
* `AT+WINGLET_TEST=AHRS,GATE,NEW|OLD` (RAM only, **default OLD**): an alternative turn rule
  (`unaided_turn_gate.hh`, host test `test_turn_gate.cpp`): a sustained one-way turn (leaky heading change >= 20 deg,
  30 s leak, and >= 2 s turning that way). Standard-rate turn fires after 8.5 s (OLD 4.2 s); a 15 deg slow hand yaw
  out and back, or a 0.65 deg/s bias residue, does not (OLD: invalid 26 s / 113 s); a 45 deg hand yaw fires both.
  Changing the default is the owner's decision (it changes what an EFB is told).
* The attitude page while not valid (firmware only; the menu does not offer the page then): instead of a static
  "AHRS not valid", it shows the reason, "Valid again in N s" and the live whole-degree pitch / roll, pushed whenever
  any of them changes (`LiveAttitude` page tag, `AttTag`), so it visibly works.
* A unit lying flat reads pitch ~-87: the horizon is 174 px off the ADI and roll is ill-defined, so tilting it hardly
  changes the picture (parity state W_cockpit_sensors_max_04 shows the same in the simulator). A "PITCH -87 / mount
  upright" tag beyond +-45 deg was tried and removed: it needs the simulator changed first (parity 0 px).

## t-0580: ~1 push/s with a valid attitude in the hand (RAMP 2.7/s)

### The limiter

`LiveAttitude::Due()` had one rule that `ATT,RAMP` bypasses: while the AHRS rest detector says the board is still
(`at_rest`: low-passed gyro within 2 deg/s **per axis** for 1.5 s, made for learning the gyro bias), a frame needs
**0.5 deg** against the drawn attitude and there is **no 1 s fallback**. RAMP forces `at_rest` off. A hand tilting
the unit slowly (under ~2 deg/s, i.e. a careful tilt, or the pauses of a quicker one) is "at rest" for that detector,
so the page pushed once per 0.5 deg: ~1/s at 0.5 deg/s, nothing while the attitude stayed within 0.5 deg.

Owner's KEYLAT (board 2, key-latency4, defaults): `attitude live frames=0 ... distinct=0 (over 102.7 s shown:
moving 0.0 s, steady 102.7 s)`. Zero live frames means `Due()` was false on every pass: with a valid attitude that
is only possible under the at-rest rule (outside it the fallback pushes any 0.05 deg change after 1 s), i.e. the AHRS
said "rest" throughout and the attitude never got 0.5 deg away from the drawn one. The menu's 5347 draws are most
likely its own 1 Hz content checks over the whole KEYLAT window (not attitude-page draws; not verified).

### Fix

* `LiveAttitude::Track()/Still()`: the quiet rule applies when the **attitude itself** stayed within 0.3 deg on pitch
  and roll for 1.5 s (`still_band_cdeg`, `still_ms`). Noise / tremor of a few hundredths keeps a still unit quiet as
  before; any slow tilt leaves the band and gets the 0.2 deg rule. The AHRS `at_rest` is no longer used by the page.
* The WingletApp e-paper push step moved unchanged into `gui/epd_loop.hh` (`EpdLoop::Step`), so the host model runs
  the firmware's code.
* KEYLAT prints, per loop pass on the page, whether a push started and if not why:
  `KEYLAT: attitude passes push=N, no push: busy N busy+ahead N busy-wait N followup N steady N steady1s N rest N
  invalid N same N other N` (busy = a non-live update runs; busy+ahead = the next frame is drawn and waits;
  busy-wait = the live partial runs, before the draw-ahead point; steady = under 0.2 deg within 1 s of the last
  push; steady1s = under 0.05 deg after it; rest = still (0.3 deg / 1.5 s) and under 0.5 deg; invalid = the
  not-valid page unchanged; same = drawn but the picture is identical). With the panel at its rate busy-wait
  dominates; a page held back by the decision shows steady / rest.

### Host app-loop model (`tools/test_epd_loop.cpp`)

Real Shell (route home -> Back = menu -> OK = Backup attitude by debounced keys; the dirty check hashes real
pixels), real RefreshPolicy / LiveAttitude / KeyLatency / `EpdLoop`; panel BUSY 363 / 1758 ms; draw 50 ms (att),
17 ms (menu); 200 ms frame rebuild; AHRS input at 120 Hz with a rest detector like SensorFusion's (2 Hz gyro LPF,
0.5 s rest LPF, 2 deg/s, 1.5 s). Distinct attitudes on the glass per second (over 100 s; in brackets: over the time
the input moves):

| input | t-0577 rule (AHRS at_rest) | t-0580 rule (attitude still) |
|---|---|---|
| RAMP 5 deg/s | 2.73 (2.73) | 2.73 (2.73) |
| hand 2-10 deg/s, pauses, tremor, yaw wobble | 2.18 (2.65) | 2.18 (2.65) |
| gentle hand 0.4-1.8 deg/s | 1.53 (2.07), rest 11041 passes | 2.12 (2.54) |
| slow hand 0.3-0.9 deg/s | **0.83 (1.25)**, rest 17595 | 1.86 (2.47) |
| still in the hand (tremor) / on a desk with +-0.12 deg drift | 0 / 0 pushes | 0 / 0 pushes |

### Fast tilts make the attitude not valid (owner, hand-held, no GNSS)

Not changed (the rules are the owner's decision). What can fire, and how to tell: `AHRS,STATS` prints
`turn ... (n arms), recovery ... (m arms)`.
* **turn** (most likely): without GNSS the 1 s low-passed rate about the vertical above 0.6 deg/s for 4 s arms a
  10 s hold (OLD gate). A hand waggling the unit has a yaw component; the owner's STATS already showed turn lpf
  0.83 deg/s. `AHRS,GATE,NEW` (one-way heading change >= 20 deg and >= 2 s one way) ignores back-and-forth hand
  motion and still catches a real turn (t-0579).
* **recovery**: Fusion counts +1 per sample while the (2 Hz low-passed) accelerometer disagrees with the attitude by
  more than 10 deg and -9 per sample within it; recovery (10 s hold) needs the count to pass 10 s worth of samples,
  i.e. ~10 s of mostly-rejected samples: only sustained hard waggling (hand accelerations of several m/s^2), not a
  single fast tilt.
* For an EFB both are right to report (an unaided turn levels the horizon wrongly; recovery means the accelerometer
  is not trusted). For the backup page in the hand, options: GATE NEW by default; or a shorter hold than 10 s.

## t-0589: phantom key presses = the KEYS injector outliving the bench session

Board 2 reported "phantom button presses" in the owner's hand on key-latency5. Read without reboot (ESP32 still boot
602, up 1809 s, never power-cycled: it ran on battery after the USB cable was pulled): KEYLAT n=228 since a
KEYLAT,RESET at the start of a KEYS,200 soak (t-0588, ~uptime 1460 s), `injector 200 presses done, 0 left`. The
board left the bench at ~uptime 1640 s with ~100 random UP/DOWN presses (0.4-3 s apart) still to go; they kept
coming in the owner's hand (UP/DOWN in menu and diag after his own BACK / OK). The injector is RAM only but does not
end with the console session.

The real key path was checked and is not a source: a failed expander read leaves `button_bits` at 0xFF (no key;
WingletI2c copies rx only on success), `I2C off until restart` = every read fails = no key; the debouncer accepts a
level only after it has held >= 25 ms over several samples (press-edge acts on that debounced edge, never on one raw
sample); nothing in key-latency4..5 touched key sampling, debounce, press-edge or PREEMPT.

Fix (gui/key_injector.hh, moved out of WingletApp so the host test runs it): any real key contact disarms the
injector and releases a held synthetic key at once; KEYS,STOP and EPD,DEFAULTS disarm it too. New KEYLAT line:
`key presses real N injected N; glitches rejected N; key reads failed N; injector stopped by a real key N`
(ButtonDebouncer::glitch_events(): contacts shorter than the debounce time). Host test tools/test_key_injector.cpp
(app order read -> inject -> debounce -> counters, 4 ms passes; KEYS,200 with the owner pressing BACK at 20 s: no
injected press after it; glitches, bouncy presses, failed reads, I2C-off); the old behaviour fails 7 checks; 9
mutations caught. Lesson for bench agents: KEYS,STOP before a board leaves the bench.
