# Winglet e-paper, round 2: flicker after a full, the fastest full, and refresh options (t-0550)

Panel GDEY027T91-FL02 (176 x 264, SSD1680). Branch `winglet/epd-refresh2` (from `winglet/next` 5a5e3693).
All numbers marked **[B2]** are BUSY times measured on **board 2** (adsbee-ci-nuc-0, room temperature) with the
new per-push log (`AT+WINGLET_TEST=EPD,LOG`). BUSY tells which waveform ran; it cannot show what the glass looks like.
Everything about how it *looks* is for your eyes (section 6).

## 1. Summary

| | before (winglet/next) | now (default) |
|---|---|---|
| End of a full refresh | `0x22 = F4`: analog booster + oscillator left **on** (a local speed trick; no reference driver does this) | `F7`: analog + oscillator **off**, as GxEPD2, Waveshare and Good Display do. The first partial powers up on its own Display Mode 2 settings |
| Periodic ghost-clearing full (every 25 content partials) | OTP full, 1.61 s waveform, several flickers | **Inverse clean**: two partials (all pixels to the inverse of the new frame, then to the new frame), **0.73 s, one flash**. Every 4th periodic full (every 100 partials) is still the OTP full |
| Screen change | partial + 1 re-drive | unchanged |
| Settle passes | 1 re-drive | unchanged (`kSettlePasses = 1`) |
| Border 0x3C | 0x80 written on fulls only | 0x80 written on every push (same value; robust if anything resets the controller) |

Every alternative is selectable at run time, RAM only: `AT+WINGLET_TEST=EPD,<key>,<value>`; `...,DEFAULTS` or a reboot
restores the defaults above (section 5).

## 2. Flicker right after a full

### 2.1 Controller state after our full, and what the first partials do

| Question | Answer | Source |
|---|---|---|
| RAM 0x24 / 0x26 after the full | Both = the frame just shown: STYLE FIX writes the same frame to both banks before the full (Good Display "basemap", GxEPD2 `writeImageForFullRefresh`) | code, `test_epd_plan` |
| Does the "previous frame" written to 0x26 on the next partial match the glass? | Yes. FIX writes **both** banks on **every** partial (0x26 = frame on the glass, 0x24 = new). The datasheet does not say what 0x26 holds after a Display Mode 1 update (ping-pong "not supported for Display Mode 1", ds 0x37 note 2), so we never rely on it: the new host test scrambles 0x26 after the full and checks that exactly the changed pixels get a transition | ds p.29, `TestStateAfterFull` |
| 0x21 (Display Update Control 1: RAM bypass/inverse) | Never written: POR `00 00` = both RAMs used normally, all 176 sources. No reference driver for this panel writes it | ds p.25 |
| 0x3C border | 0x80 (VBD = VCOM, not driven) on fulls and partials, no toggling. GxEPD2 uses 0x05 (follow LUT1) for both; Waveshare 0x80 before partials. Selectable: `BORDER` | ds p.32, refs |
| Display mode of the 0x22 value | Full `F4/F7` = Display Mode 1 (bit 3 = 0); partial `FC` = Display Mode 2 (bit 3 = 1). Both set bit 5 (load temperature) and bit 4 (load LUT): **temperature and the OTP LUT are reloaded on every refresh**, so a partial never runs the Mode 1 LUT | ds p.26 |
| Is the waveform of the first partials after a full different? | **No [B2]**: first partial after a full 363-366 ms, later partials 362-367 ms, in every variant (F4, F7, reset before the partial). Same LUT length | `logs/af.log` |
| Does the controller need the partial "init" again after a full? | Not for RAM or registers (we rewrite both banks and the 0x22 byte loads everything). Waveshare's `EPD_2IN7_V2_Display_Partial` pulses RST before every partial; selectable as `AFTERFULL,RESET`; it changes no timing [B2] | Waveshare ref |
| Analog rails between a full and the next partial | **Before: left on** by the full (bits 1:0 of F4 = 00), so the first partial starts with the full's rails up. Now `F7`: off; the power-off stage shows as **+142 ms BUSY at the end of every full [B2]** (1616 -> 1758 ms; GxEPD2 measured 141 ms for its power-off), so it really happens | [B2] |

### 2.2 Mechanism

Ruled out by the timings and the code: a RAM mismatch (both banks are written every time), the partial running the
Mode 1 LUT (FC reloads the Mode 2 LUT; the first partial's waveform length is the same as every other), border toggling
(0x80 throughout), a missing re-init (the reset variant times identically).

Two mechanisms remain, and BUSY cannot separate them. Each is selectable so you can confirm by eye:

1. **The full's analog rails carried into the next partial** (most likely). Our driver was the only one leaving the
   booster on after a Mode 1 full (`F4`). VGH/VSH/VSL/VCOM come with the loaded waveform setting. If the partial's
   "enable analog" stage does not re-trim rails that are already up, the first partial after a full runs with the full
   waveform's voltages: stronger drive, visible on the unchanged ("hold") pixels too. Each later partial starts
   from partial rails. With the booster left on, VCOM also stays on the panel for the seconds between the full and the
   first partial. **Fix: `F7` (default)**. A/B: `AFTERFULL,KEEP` (old) vs `AFTERFULL,OFF` (new) vs `AFTERFULL,RESET`
   (also hardware-resets before the first partial).
2. **Optical state after a Mode 1 full.** The OTP partial drives unchanged pixels with its hold waveforms (LUT0/LUT3)
   on every partial. t-0528's settle passes were visible for this reason. On a freshly cleaned panel this shimmer may
   look stronger until the pixels settle into the "partial-driven" state. **Mitigation: the inverse clean
   (`FULL,INV`, now the default periodic full)**: it ends the clean with partial waveforms, so the panel is already in
   that state. If the shimmer is the problem on *every* partial, the only cure is a register LUT without hold drive
   (`LUT,PLAIN`, section 4), which is not temperature compensated.

## 3. The fastest full refresh

Measured on board 2: the OTP Display Mode 1 full with the temperature register forced via `0x1A` (`FULL,FAST,<C>`:
`0x1A = C`, `0x22 = D7`). BUSY includes the 142 ms power-off tail:

| Forced temperature (C) | 0, 10 | 25, 40, 50, 60, 70, 80 | 90 | 100, 110, 127 | sensed (room) `F7` |
|---|---|---|---|---|---|
| BUSY [B2] | 3875, 3876 | 1753-1756 | 2235 | 1832-1836 | 1758 (`F4`: 1616-1622) |
| Waveform (minus 142 ms) | **3.73 s** (cold setting, the datasheet's "3 s") | **1.61 s** | 2.09 s | **1.69 s** (vendor "fast", datasheet 1.5 s) | 1.61 s |

- **What `FULL,FAST` did before:** `0x1A = 100 C` and `0x22 = D4`. This is GxEPD2's `useFastFullUpdate` (`0x1A 0x64`,
  `0xD7`, measured 1627 ms there) and Good Display's fast mode (`0x1A 0x64`, `0x22 0x91` load, `0xC7` display; our boot
  `Display()` = `C4`). It forces the OTP search into the 100 C waveform setting, **1.69 s on this panel**. At room
  temperature the sensed full already selects the **1.61 s** setting, so "fast" was 5 % slower, not faster (board 1:
  1.70 vs 1.54-1.63 s, the same picture).
- **No OTP full is faster than 1.61 s** at any forced temperature from 25 to 127 C. The fast mode's real value is in
  the cold: at 0-10 C the sensed full takes 3.7 s, while a forced 25-80 C or 100 C full stays at 1.6-1.7 s. But it is
  then driven with a warm waveform, which is weaker than the panel needs. GxEPD2: "set false for extended (low)
  temperature range". Vendor fast waveforms are DC balanced by design.
- **Inverse clean (`FULL,INV`): 2 x 363-365 ms = 0.73 s, one flash [B2].** Every unchanged pixel makes a full round
  trip (X -> not X -> X, DC balanced). Every changed pixel makes one transition to its new value. It uses the
  temperature-compensated OTP partial waveforms (`FC` reloads the temperature), so it also works in the cold. It clears
  ghosts less deeply than the multi-phase OTP full, so the default keeps a real OTP full every 4th time (`FULL,INV,4`).
- Default for the periodic full: **INV with an OTP full every 4th** (0.73 s three times, then 1.61 s). Screen changes
  stay partials (no full). The slow full stays selectable: `FULL,NORMAL` (OTP every time), `FULL,FAST[,C]`.

## 4. Refresh strategies for this UI

Partial = OTP Display Mode 2, 363-366 ms [B2]; 0.42 s in the datasheet; 459 ms by GxEPD2. Datasheet advice: a full
after 5 partials.

| Strategy | What you see | Speed | Ghosting | Wear / DC | Temperature | Complexity |
|---|---|---|---|---|---|---|
| **Partial + 1 re-drive** (current) | change, then a second faint refresh 0.4 s later | 2 x 0.365 s per change | low: the re-drive deepens the changed pixels | 2 transition drives per change, balanced over a pixel's history | OTP, compensated | done |
| Partial only (`SETTLE,0`) | one refresh per change | 0.365 s | slightly more residual (owner: "tiny visible improvement" from the 2nd) | least | compensated | done |
| Full (OTP) on every page change | multi-flicker on every menu step | 1.61 s + power-off | none | most drive per change | 3.7 s when cold | `STYLE,NEW`-like; not recommended |
| Inverse clean on every page change | one flash per page change | 0.73 s | very low | 2 transitions per pixel per page | compensated | small (not wired; `PERFULL,1` gives it after every partial for a look) |
| Periodic full every N partials (now 25) | a flash every ~25 data changes | 0.73 s (INV) / 1.61 s (OTP) | bounded | small | INV compensated; OTP slow when cold | done |
| Full on idle only | no flash while you use it | - | ghosts accumulate while busy | small | - | small: a timer in WingletApp (not implemented) |
| Full after M minutes | flash at a time you did not cause | - | bounded in time, not in partials | small | - | small (not implemented) |
| Windowed partial (clock, status word) | same as a partial | saves only SPI (5808 B = 2.3 ms at 20 MHz): **the SSD1680 drives all 264 gates in every update**, so the 0.365 s waveform does not shrink and unchanged pixels still get the hold drive | same | same | same | medium; **no benefit** |
| Inverse clean, selective (only pixels changed in the last N partials get the round trip) | flash only where ghosts can be | 0.73 s | targeted | less than INV | compensated | medium: per-pixel history (a 5808 B "dirty since clean" mask) |
| Dithered clear / per-pixel history waveform | - | - | - | - | - | needs a register LUT per class; not worth it on this panel |
| Custom partial LUT (`LUT,PLAIN/REINF/FAST5`, t-0531) | PLAIN: no hold shimmer at all; FAST5: ~0.2-0.25 s | faster | PLAIN: more ghosting; REINF: DC build-up risk | REINF/FAST5 unbalanced | **not compensated**: weak when cold, harsh when hot | exists as an experiment; would need a temperature table |
| Battery vs USB policy | - | battery: `SETTLE,0`, `PERFULL,50`, `PWROFF,1` (+140 ms BUSY per partial, booster off between refreshes) | more ghosting on battery | less | - | small: switch on the charger state (not implemented) |
| What vendor apps do | e-readers: partials per page, a full flash every ~6 pages, fast mono mode for menus; Good Display / Waveshare demos: full at start, partials, full every 5; GxEPD2: full first, then partials, full on demand | | | | | |

## 5. Recommended configurations and the A/B

All commands on the console at 115200; RAM only; `DEFAULTS` restores A. **Never `AT+WINGLET_TEST=ALL`** (buzzer).

**A. Default (this image).** Partial + 1 re-drive, power-off after fulls, periodic full every 25 = inverse clean, real
OTP full every 4th.
```
AT+WINGLET_TEST=EPD,DEFAULTS
```
**B. Quiet.** Only an OTP full, rarely: `AT+WINGLET_TEST=EPD,FULL,NORMAL` then `AT+WINGLET_TEST=EPD,PERFULL,100`.
**C. Cleanest.** OTP full every 25 (the old cadence, now with power-off): `AT+WINGLET_TEST=EPD,FULL,NORMAL`.

Compare by eye:
1. **Flicker after a full** (the main question): `AT+WINGLET_TEST=EPD,FULL,NORMAL` and `AT+WINGLET_TEST=EPD,PERFULL,3`
   (a full every 3 partials, so you see many), then switch `AT+WINGLET_TEST=EPD,AFTERFULL,KEEP` (old) / `...,OFF` (new) /
   `...,RESET`. Each change does one full at once. Are the partials just after the full still extra flickery with OFF?
2. **Inverse clean vs OTP full**: `AT+WINGLET_TEST=EPD,PERFULL,3`, then `...,FULL,INV,0` (inverse every time) vs
   `...,FULL,NORMAL`. Do you like the single 0.73 s flash? Does it leave ghosts the OTP full removes? Are the partials
   after it calmer than after the OTP full (mechanism 2)?
3. **Hold shimmer** (only if 1 and 2 do not cure it): `AT+WINGLET_TEST=EPD,LUT,PLAIN`. If partials stop flickering
   entirely, the flicker is the OTP hold drive (back with `...,LUT,OTP`).
4. **Border**: `...,BORDER,WHITE` (driven white by fulls) vs `...,BORDER,VCOM` (default). Does the frame around the
   active area look different?
5. Settle: `...,SETTLE,0` vs `1` (you saw a tiny improvement from the 2nd refresh).
6. Cold (fridge, ~5 C): `FULL,NORMAL` vs `FULL,INV,0`: OTP full ~3.7 s vs 0.73 s; does INV still clean?

`AT+WINGLET_TEST=EPD,LOG` lists the last 48 pushes (time, kind, 0x22 byte, BUSY ms, which RAM / temperature / border
/ reset), `AT+WINGLET_TEST=EPD` the per-kind statistics, `...,FORCE` one full now.

## 6. Only your eyes can confirm

Whether the after-full flicker is gone with `AFTERFULL,OFF` (and which mechanism it was), whether the inverse clean
clears ghosts well enough and looks acceptable, the border look, and the cold behaviour. BUSY times prove which
sequences and waveforms ran, not how they look.

## 7. Implementation and verification

- `epd_ram_plan.hh`: border per push (FIX), forced temperature per full, the inverse clean (`CleanStart` /
  `CleanFinish`), the 0x22 byte rules (`FullCtrl`, `PartialCtrl`, `LeavesAnalogOn`) and `DeepFullDue`. Legacy styles
  keep their exact bytes.
- Driver: `Tuning` full_mode / full_temp_c / deep_every / full_poweroff / part_poweroff / reset_after_full / borders,
  per-push log, `ForceFull()`, `PushFollowUp()`; WingletApp pushes the clean's second half and asks for a frame on a
  re-stage. Hook keys `FULL`, `AFTERFULL`, `PWROFF`, `BORDER`, `FORCE`, `LOG`.
- Host tests: `test_epd_plan` (exact bytes per style and option, state after a full with 0x26 scrambled, rails model,
  inverse clean per pixel incl. DC, cadence); mutation check 30/30 killed (`scripts/mutate.py`). All Winglet host tests
  pass; parity 102/102 states at 0 px, fit gate 0 FAIL (worst set 34 legal cuts).
- Simulator display model (winglet-ui-sim t0543): **not contradicted**, not changed. It models a partial by the
  (old, new) RAM pair and an exact full; the power-off stage has no optical effect in the model, and the inverse clean
  is two partials whose end state the model already gets right.
- References: GxEPD2 `GxEPD2_270_GDEY027T91.cpp` (GPL-3.0, this panel); Waveshare `EPD_2in7_V2.c` (MIT-style, this
  panel); copies in `/workspace/agents/worker-10/t0531/src`. SSD1680 Rev 0.14 and GDEY027T91-FL02 datasheets in
  `references/Winglet/` on main. The Good Display sample sequence (fast mode via 0x1A + 0x91/0xC7, basemap then
  partials) is as used by both drivers above; its source was not available here.
