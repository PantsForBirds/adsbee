# Parity harness: the firmware UI against the simulator, pixel for pixel

The firmware's Winglet UI (`gui/ui_*.cpp`, `gui/screens/scr_*.cpp`) is a port of the simulator's concept #5
("Production", `winglet-ui-sim src/concepts/c5_production.js` + `src/concepts/wl/`). This harness renders the
simulator's states with the FIRMWARE's code on the host and compares them with the simulator's framebuffers.
Target: 0 px in every state's compare region.

## Run

```sh
# one command: export the fixtures from a simulator checkout (needs data/), build, compare
tools/parity/run.sh /workspace/projects/winglet-ui-sim-t0473 /tmp/parity-work            # all states
tools/parity/run.sh /workspace/projects/winglet-ui-sim-t0473 /tmp/parity-work F2 K0      # by id prefix
python3 tools/parity/to_png.py /tmp/parity-work/out F20_menu_cockpit                     # firmware | sim | diff

# or step by step
(cd <sim> && node tools/parity/export_fixtures.mjs <fixtures dir>)    # states: <sim>/tools/parity/states.json
tools/parity/build.sh <out dir>                                       # g++, -ffp-contract=off
<out dir>/parity <fixtures dir> <results dir> [id prefix ...]
```

Exit status 1 when a `foundation` state fails; task states that are not implemented yet print `pending`.

## Fit gate and every host test (t-0480)

```sh
<out dir>/parity --fit-gate <fixtures dir> <results dir>     # also fails on any cut number or unmarked cut
tools/run_host_tests.sh <work dir> <sim checkout>             # every host test: ui_input, ui_history, ui_scope,
                                                              # ui_settings, frame_sources, NMEA gtest, parity + fit
                                                              # gate on states.json and on states_worst.json
```

`--fit-gate` installs `g_fit_cut_hook` (ui_text.hh): every cut `Fit()` makes is listed; a cut string with a digit,
or a cut without the `..` marker, fails (the firmware twin of the simulator's `tools/t0467/fit_gate.mjs`).
`states_worst.json` (made by the simulator's `tools/parity/make_worst_states.mjs`) holds the fit gate's worst-case
frames (`tools/t0467/worst_frames.mjs`: 45,000 ft, 4-digit speeds, 8-character callsigns, long IPs and feed names...)
on every screen per mode: they are compared pixel for pixel too.

The exporter renders with `deviceText` (the device's text: no simulator-only notes about its recordings in the
diagnostics) and accepts `manual` (extra MANUAL device state on top of the preset) and `worst` in a state.

## What a state is

`states.json` (in the simulator, `tools/parity/`) lists each state: scenario, UTC time, MANUAL device preset, mode,
settings, a key script (`"down"`, `"long:back"`), the owner (`foundation`, `a` … `e`, see `build/tasks.md`) and the
compare mask (`full` = whole screen; since t-0480 every state compares the full screen). The exporter replays the scenario into c5 exactly like the simulator's `runShot`
(`tools/t0467/shot_lib.mjs`), and writes per state:

- `fixture.txt`: the settings, the model memory just before the last tick (history buffers, "EFB was connected",
  silenced alerts, position-report counters), the last tick's UiFrame (every field the design uses, every aircraft),
  the key script, the expected screen name + the four key hints after boot and after every key, the LEDs in both
  flash phases, the compare regions;
- `expected.pbm`: the simulator's 1-bit framebuffer.

The harness builds a `UiFrame` from it, restores the memory, runs the key script through the real `Shell`
(press -> long or short, as `ButtonDebouncer` reports them), renders, and checks:

| Check | What |
|---|---|
| steps | screen name and hints after every key (key paths) |
| leds | port and key LED colours, both 500 ms phases |
| px diff | framebuffer pixels that differ inside the compare regions (0 = pass) |
| (outside) | differences outside the regions: informational (screen content owned by a task) |

Results: `<results>/<id>.actual.pbm`, `.expected.pbm`, `.diff.pbm`.

## Adding a state

Add it to `states.json` in the simulator (owner = the task that draws it), re-export, run. When a task finishes a
screen, switch its states' mask from `frame` to `full` where they were frame-only.

## Known limits of exact parity

- Math library: the simulator runs on V8 (fdlibm `sin`/`cos`/`atan2`), the host on glibc. Both are within 1 ulp; a
  difference only shows when a value lands exactly on a rounding boundary. `Math.hypot`, `Math.round`, `toFixed`,
  `toLocaleString` are reproduced exactly (`ui_model.cpp` Js* helpers).
- `localeCompare` (list order for aircraft at equal distance) is approximated by an ICU-like ASCII collation.
- Terrain is not in the headless simulator (no tiles in node), so traffic states compare without terrain; the
  terrain renderer has its own golden test (`winglet-ui-sim tools/terrain_golden_test.mjs`).
