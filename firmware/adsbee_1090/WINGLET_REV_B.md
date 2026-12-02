# ADSBee Winglet Rev B

Firmware support and bring-up checklist for Winglet Rev B (PantsForBirds/internal
`projects/adsbee/kicad/adsbee_winglet`, Rev A = b224166, Rev B = 879f812..33d8ca9).

## Selecting the revision

The ESP32 picks the wiring from the revision letter in the part code (character 10, after the 9-digit part
number, e.g. `010260008B-20261113-000001`), which it reads from the RP2040 at boot. Part codes are 26
characters: `NNNNNNNNNR-YYYYMMDD-VVXXXX`. Without the leading `0` the letter lands at character 9 and the board
falls back to Rev A.

- `B`: Rev B wiring.
- `A`, or anything else including no letter: Rev A wiring. Running Rev B wiring on a Rev A board would
  drive I2S into the buzzer MOSFET and the CO sensor pins, so Rev A is the safe fallback.
- Check with `AT+DEVICE_INFO?`. Set the part code with `AT+DEVICE_INFO=DEDBEEF,,<part code>` if the letter is
  wrong (this form leaves the OTA keys empty; pass the device info version as the second argument to keep
  existing keys), then `AT+REBOOT`.
- GNSS is a factory setting: the firmware doesn't turn it on at boot. `ADSBeeAT.write_device_info()` (`software/adsbee`) turns it
  on for a Winglet part code. When setting a part code by hand, do it too: `AT+GNSS=1,UBX_MIA`,
  `AT+RX_POSITION=GNSS`, `AT+SETTINGS=SAVE`. (For now `AT+SETTINGS=RESET` after the part code is written also sets
  them, from the Winglet case in `ResetToDefaults()`, and resets every other setting.)
- `AT+WINGLET_TEST=REV` prints what the ESP32 detected.

## Hardware changes and firmware impact

| Rev B change | Firmware impact | Done in this branch |
|---|---|---|
| NS4168 I2S class-D amp (U22) drives the buzzer. BCLK=GPIO1, SDATA=GPIO2, LRCLK=GPIO21, CTRL=FXL6408 A pin 2 (R72 pull-down). Rev A drove the buzzer from a MOSFET on GPIO21 | New I2S output. CTRL must stay low when idle (13 mA quiescent) | `Buzzer` has an I2S drive: a sine tone task, with CTRL raised only while sound plays. LEDC drive kept for Rev A |
| Buzzer changed to HC9650 5.5 Ω (BZ1), fed from the amp's bridged output on VCC | Full scale is >1 W | Default volume is 30%. `BUZZER` test takes a volume argument |
| CO sensor FC-CO-5000, AS2333 op amp and JFETs removed. GPIO1/2 are now I2S | CO driver must not claim GPIO1/2 | CO sensor init/update skipped on Rev B |
| AHT20 humidity sensor (0x38) removed | Driver would fail init | AHT20 skipped on Rev B |
| MMC5603 magnetometer moved to the LSM6DSV sensor-hub bus (IMU_SDA/SCL, 3.3k pull-ups R83/R84). R87/R88 fitted, R85/R86 (to ESP32 I2C) not fitted | ESP32 can't reach it over I2C | New LSM6DSV sensor-hub API (`Shub*`). `Mmc5603` runs through it: config writes via SLV0 write-once, continuous 9-byte read at 60 Hz via SLV0+SLV1. The IMU is reset at every ESP32 boot, and the hub master registers are reset before each read setup (see Bench validation) |
| LTR-329 and SPA06 can be jumpered to either bus. Default: ESP32 I2C (R90/R92, R94/R96 fitted) | None at default population | Unchanged. `I2C` test flags parts that are missing or in an unexpected place |
| IMU INT1/INT2 select moved from JP3 to 0R R81 (INT2, fitted) / R82 (INT1, DNP) | Same as the Rev A default (INT2 to GPIO4) | None needed |
| SPA06 address select moved from JP4 to R79 (pull-down, fitted) / R80 (DNP) | Same address (0x76) | None needed |
| Front light: AP3019A CTRL tied to +3V3. FRONTLIGHT_CTRL (GPIO46) PWM goes through an RC filter (R67 10k / C17 0.1 µF) and R68 100k into FB. 0% PWM = full brightness, 100% = very dim. Current sense R33 12 Ω → 51 Ω | Duty is inverted. The light can't be turned off. PWM must be well above the 159 Hz filter corner | `front_light_inverted` + 20 kHz PWM on Rev B. LEDC starts at 100% duty (dimmest) |
| microSD socket changed: Molex 104031 → SHOU HAN TF PUSH (C393941). Card detect now on J10 pin 9 (DET); was pin 10 with pin 9 grounded. ESD diodes D25-D32 added | Detect polarity may differ | Polarity is configurable per revision. Rev B assumes active-low (unconfirmed). `SD` test prints the raw level |
| D23 (1N4148) between SW7 and ~USB_BOOT. FXL6408 B pin 0 now reads only SW7 | Rev A saw RP2040 flash chip-select pulses as spurious presses of button bit 0. Pin must never be driven low (D23 would assert ~USB_BOOT) | Pin stays an input with pull-up. `BUTTONS` test counts SW7 presses to check for spurious events |
| Battery: LiPo 6060100 → 706292 semi-solid, 6700 mAh | BQ27427 design capacity | Design capacity 6700 mAh on Rev B (5000 on Rev A). Chem B (4.2 V), confirmed for the 706292 |
| 1090 MHz input: TFS1090F SAW filter (X1) after the PIN-diode limiter (JP2 default). PIN-diode limiters (D21/D24 TPM3810B) plus BAT15 schottkies (D33/D34) on the 1090 and sub-GHz inputs. 100 pF series caps C46/C67 | Some extra insertion loss. RSSI calibration may shift | None. Check sensitivity/RSSI on the bench |
| R5 (BLB01 LNA supply) 287 Ω → 6.8 kΩ | LNA bias current would drop from about 10 mA to under 0.5 mA, if intended | None (intentional, confirmed) |
| Input diode D18 30 V → 60 V, extra VCC bulk caps C83-C86, debug connector moved, SW3 → TS32 switch | None (J6 debug connector pinout unchanged) | None |

## Self-test commands

Run these on the RP2040 USB console. The ESP32 prints its results to the same console.

```
AT+WINGLET_TEST=HELP
AT+WINGLET_TEST=REV
AT+WINGLET_TEST=I2C
AT+WINGLET_TEST=BATT
AT+WINGLET_TEST=MAG[,samples]
AT+WINGLET_TEST=IMU[,samples]
AT+WINGLET_TEST=AHRS[,seconds]
AT+WINGLET_TEST=SD[,kb]
AT+WINGLET_TEST=BUZZER[,hz[,ms[,volume_pct]]]
AT+WINGLET_TEST=SIREN[,ms]
AT+WINGLET_TEST=LIGHT[,pct[,seconds]]
AT+WINGLET_TEST=BUTTONS[,seconds]
AT+WINGLET_TEST=EPD[,RESET]           (e-paper refresh timing, t-0531)
AT+WINGLET_TEST=EPD,STYLE,FIX|NEW|OLD  (e-paper A/B, RAM only, t-0543: FIX = shipped; NEW = t-0532; OLD = jason/winglet)
AT+WINGLET_TEST=ALL
```

## Rev B validation checklist

Flash `combined.uf2` first. On the first boot the RP2040 reflashes the ESP32 and CC1312, because the
version is 0.9.1-rc250.

**Version numbers on this branch.** Dev builds used 0.9.1-rc250 to rc255. The RC field is 8 bits
(`kFirmwareVersionReleaseCandidate` is a `uint8_t`, so rc256 would wrap to 0, which means the final 0.9.1 release).
From the merged GNSS + AHRS build on, dev builds use unique RC numbers counting down from rc249: rc249 (merge),
rc248 (GNSS module hardware keys left to the module, t-0278), rc247 (one explicit GNSS configuration for every
module, including the MAX-M10S hardware keys, Airborne <2g, read-back verified, t-0282; next: rc246).
Only equality matters: the RP2040 reflashes the ESP32 whenever their versions differ (`main.cc`), so a lower RC is
not treated as older.

1. **Revision**: `AT+WINGLET_TEST=REV`
   - Pass: `Rev B`, `buzzer=NS4168 I2S`, `front_light=FB-inverted@20000Hz`, `mag_bus=IMU sensor hub`,
     `battery=6700mAh`.
2. **I2C population**: `AT+WINGLET_TEST=I2C`
   - Pass: found 0x29 0x3F 0x43 0x44 0x55 0x76; no 0x30 or 0x38; `I2C: PASS`.
   - 0x30 present means R85/R86 are fitted.
3. **Buzzer / amplifier**:
   - `AT+WINGLET_TEST=BUZZER`
     - Pass: an audible 2.7 kHz tone for 0.5 s, and `CTRL high` in the output.
     - Scope: 512 kHz BCLK on TP60 and 16 kHz LRCLK on TP79 while sounding. BUZZER_CTRL (TP92) high
       during the tone, then low about 100 ms after it ends.
   - `AT+WINGLET_TEST=BUZZER,2000,1000,10` then `...,60`
     - Pass: audibly louder at 60%, with no distortion or brownout.
     - Measure the VCC droop at 60-100%.
   - `AT+WINGLET_TEST=SIREN,3000`: a 2.4-3.0 kHz sweep for 3 s.
   - Idle current: compare board current with CTRL low against the Rev A baseline. The amplifier
     shutdown current should be about 1 µA.
4. **microSD**:
   - With a FAT32 card inserted, `AT+WINGLET_TEST=SD`
     - Pass: `detect line LOW (active-low) -> card present`, card name and size, write and read+verify
       `ok`, `SD: PASS`. Note the KB/s figures.
   - Remove the card, wait 1 s, run `AT+WINGLET_TEST=SD` again.
     - Pass: `detect line HIGH -> no card`.
     - If the levels are reversed, the TF PUSH detect switch is normally closed: set
       `sd_cd_active_low = false` for Rev B in `winglet_board.cpp`.
   - Hot-plug: the ESP32 console logs `Card inserted; mounting.` and `Card removed; unmounting.`
5. **Magnetometer through the IMU sensor hub**: `AT+WINGLET_TEST=MAG`
   - Pass: `bus=IMU sensor hub`, product_id 0x10 (0x00 is accepted on early parts), |B| mean
     25-65 µT away from magnets, close to 20 decoded samples for 20 polls (a frozen hub shows 0-1), readings
     change as the board rotates, `MAG: PASS`.
   - `NACK` warnings in the ESP32 log mean the hub can't reach 0x30: check R87/R88, R83/R84 and the
     IMU_SDA/SCL routing. The test prints the raw hub bytes. If the boot-time init failed, it dumps the
     IMU/hub registers and retries the init.
   - An axis pinned at ±3200 µT means raw 0 or full scale, i.e. a broken read, not a field.
   - Then rotate the board flat through 360°. The heading on the compass screen should follow.
5b. **IMU / AHRS**: `AT+WINGLET_TEST=IMU` with the board at rest.
   - Pass: |a| 900-1100 mg, gyro < 5 dps, die temperature plausible, quaternion valid and updating with
     |q| = 1, `IMU: PASS`.
6. **Battery / charging**:
   - `AT+WINGLET_TEST=BATT` on battery only.
     - Pass: voltage 3.0-4.45 V matching a DMM, `design 6700mAh`, plausible SOC, negative avg current,
       `power_good=0`.
   - Plug in USB-C and run it again.
     - Pass: `power_good=1`, `charging=1`, positive avg current, no faults. The charge LED (D17) is lit.
   - Charge voltage is 4.2 V (confirmed).
7. **Front light**:
   - `AT+WINGLET_TEST=LIGHT,100,10`: brightest.
   - `AT+WINGLET_TEST=LIGHT,50,10`: visibly dimmer.
   - `AT+WINGLET_TEST=LIGHT,0,10`: very dim but on (expected on Rev B).
   - Pass: brightness is monotonic with pct, with no audible whine or flicker.
   - Afterwards, cover the LTR-329: auto-brightness resumes.
   - Note: the light is at full brightness during ESP32 reset/boot, until LEDC starts (GPIO46 is low).
8. **Buttons / SW7**: `AT+WINGLET_TEST=BUTTONS,20`
   - Press SW7 (B4, Enter/Back) 5 times and the other buttons once each.
   - Pass: exactly 5 SW7 presses counted, and no bit-0 changes while SW7 is untouched. Also check during
     USB traffic: on Rev A the flash chip-select toggled bit 0.
   - Holding SW7 while plugging in USB still enters the RP2040 bootloader.
9. **RF front end** (no firmware change):
   - Compare `AT+TL_READ` (trigger level, which follows the noise floor and so the LNA gain), the aircraft RSSI and the aircraft count with a Rev A unit on the same antenna, or with a
     signal generator per firmware/AGENTS.md (feeds off, ICAO 0xBEE000-0xBEE0FF, never above 0 dBm).
   - R5 6.8 kΩ is intentional (Jason). Bench result with a Bee Waggler: see Bench validation.
10. **Regression**: map, GNSS fix, Wi-Fi and the EPD UI behave as on Rev A. `AT+WINGLET_TEST=ALL`
    prints PASS for REV, I2C, BATT, MAG, IMU, SD and BUZZER (BATT and the 0x55 gauge need a cell).

## Bench validation (t-0270, 2026-11-13)

Two hand-built Rev B boards on the CI NUC, both USB-powered with **no cell** (Jason removed them), firmware
0.9.1-rc251 (`claud/winglet-revb`):

| Board | RP2040 flash UID | Part code (placeholder) | USB |
|---|---|---|---|
| 1 | E4656870673C4339 | `010260008B-20261113-000001` | bus-powered hub shared with a PlutoSDR; Waggler RF cables attached |
| 2 | E465687067474639 | `010260008B-20261113-000002` | NUC port directly; no RF cables |

Both arrived with blank RP2040 flash and a blank EEPROM (part code all 0xFF). The part codes are placeholders from
Jason (date + serial 000001/000002).

### Results

| Feature | Board 1 | Board 2 | Notes |
|---|---|---|---|
| Revision detect (`REV`) | PASS | PASS | Rev B, NS4168 I2S, FB-inverted light @20 kHz, SD active-low, mag on IMU hub, 6700 mAh |
| I2C population (`I2C`) | PASS with cell; FAIL without | FAIL (no cell) | 0x29 0x3F 0x43 0x44 0x76 found. 0x55 BQ27427 needs the cell (it ran on board 1 before the cell was removed: 3970 mV, 78 %) |
| Magnetometer (`MAG`) | PASS | PASS | |B| 62 µT / 36 µT, noise sd 0.2-0.3 µT, survives ESP32 reboots (after the LSM6DSV fixes below) |
| IMU / AHRS (`IMU`) | PASS | PASS | |a| 1007 mg, gyro < 0.8 dps at rest, quaternion valid and unit length |
| Fuel gauge / charging (`BATT`) | needs cell | needs cell | MP2722: power_good=1, no faults; IIN_LIM 500 mA (D+/D- "unknown", CC default USB) |
| Buzzer (`BUZZER`) | PASS (heard by Jason) | drive runs, no errors | |
| Siren (`SIREN`) | drive runs, no errors | drive runs, no errors | listening check |
| Front light (`LIGHT`) | PWM runs, no errors | PWM runs, no errors | brightness vs pct is a visual check |
| microSD (`SD`) | detect HIGH = no card | detect HIGH = no card | card insert/remove is a manual check |
| Buttons (`BUTTONS`) | idle 0x0F, no spurious SW7 | idle 0x0F, no spurious SW7 | presses are a manual check |
| 1090 MHz decode | PASS | (no RF cable) | Waggler TX2A -> 1090 input, see sweep |
| UAT 978 decode (CC1312) | PASS | (no RF cable) | Waggler TX1A -> sub-GHz input, see sweep |
| GNSS (MAX-M10) | module healthy, NMEA/UBX OK | same | no fix indoors (0-1 satellites, antenna status unknown) |
| Wi-Fi AP | up (`ADSBee1090-0261113000001`) | up (`...000002`), beacon seen from the NUC | STA/feeds not configured |
| E-paper UI | no ESP32 panic/WDT resets | no ESP32 panic/WDT resets | content is a visual check |
| Coprocessor update from the UF2 | PASS | PASS (boot-time path) | ESP32 reflashes when versions differ; CC1312 by CRC |
| Soak (USB only, no cell) | RP2040 35 min, no resets/USB drops, MAG/IMU 7/7; ESP32 BROWNOUT on every new aircraft (see power) | 32 min: no RP2040 or ESP32 reset (POWERON throughout), 0 SPI errors, MAG/IMU 7/7 | |

### Waggler sweeps (board 1, uncalibrated Bee Waggler gateware 2.1.0, `cal=default`)

Frames: DF17 ident for BEE001 (`8DBEE001200CC055105820047D75`), UAT basic ADS-B for BEE002, 100 frames per level at
50/s, counted from `AT+PROTOCOL_OUT=CONSOLE,RAW`. RSSI is the receiver's reported value.

| Level dBm | 1090 decoded | 1090 RSSI | UAT decoded | UAT RSSI |
|---|---|---|---|---|
| -40 | 99 % | -31 | 94 % | -39 |
| -60 | 90-98 % | -59..-61 | 92 % | -60 |
| -70 | 94 % | | | |
| -80 | 76-85 % | -78 | 94 % | -80 |
| -84..-86 | 66-78 % | -83 | | |
| -88..-90 | 54-75 % | -83..-84 | 95 % (-90) | -90 |
| -92 | 3 % | | | |
| -95 | 0 % | | 94 % | -94 |
| -98 | | | 14 % | -98 |
| -100 | | | 0 % | |

- 1090: 50 % at about -90 dBm. The 88-94 % plateau between -60 and -80 dBm matches the 1090U run with the Pluto
  Wiggler in `/library/2026-11-06-adsbee-fw-update-and-receiver-shootout-33/files/sweep_1090.csv`, so it's the method,
  not Rev B. Raising `AT+TL_OFFSET` from 600 to 900 mV moved -88 dBm from 63 % to 75 %.
- UAT: flat ~94 % down to -95 dBm, 50 % at about -97 dBm.
- The Waggler is uncalibrated, so absolute levels are approximate. The expected 3-4 dB extra loss of the Rev B SAW
  filter and limiter needs a side-by-side run with a Rev A or 1090U on the same Waggler.
- Waggler port 1 (UAT cable) also reaches the 1090 input: 37 of 50 Mode S frames decoded at -60 dBm.

### Fixes from this bench run

| Commit | Fix |
|---|---|
| `1249964b` | USB hot-plug timer dropped the D+ pull-up mid-enumeration (`error -71` loops on Linux, both boards). Now only after 2 s of bus silence |
| `b6eb7d5d` | CO status LED off on Rev B (aux LED, function TBD) |
| `b96a85c0` | Wi-Fi SSID/hostname built from a blank part code (`ADSBee1090-` + 0xFF) and kept after provisioning; now repaired at load |
| `2c20d5b6` | LSM6DSV: IMU reset at every ESP32 boot (the IMU stays powered, so stale hub/bank state wedged the magnetometer); RST_MASTER_REGS before hub reads (SLV0 stops reading after a write-once: X garbage, Y/Z = 0); hub reconfigured with the accelerometer off |
| `0ec527f4` | Self-test: `IMU` test; `MAG` raw bytes, noise and init diagnostics; `BATT` MP2722 register dump |
| `d9bce658` | Version 0.9.1-rc251 so boards on the rc250 bench build get the new ESP32 image |
| `7d691c61` | RP2040 ESP32-version-mismatch message printed the wrong fields |
| `68563b5b` | Docs: Jason's answers, part code format (`010260008B-...`, 9-digit part number), `LOG_LEVEL` help text |

### Power without a cell

- The MP2722 limits input to 500 mA (D+/D- detection "unknown", Type-C CC "default USB").
- Board 2 on a NUC port: VINDPM off, ESP32 and Wi-Fi AP stable for the whole soak.
- Board 1 on the bus-powered hub (shared with the PlutoSDR): the charger is in VINDPM (input sagging to the
  4.36 V limit). The RP2040 stays up, but the ESP32 resets with reason BROWNOUT each time traffic first appears
  (7 of 7 checks in 35 min, Mode S or UAT). With the Wi-Fi AP off it doesn't happen. Capping the Wi-Fi TX power (11 dBm
  and 2 dBm tried) didn't help, so it's the supply margin, not the PA. That change was not kept.
- Use: a cell, a direct USB port, or a powered hub. Without a cell, a weak or shared bus-powered hub is not enough.

### Open issues

- **Board 2: `AT+ESP32_FLASH` fails** ("Cannot connect to target", error 2/9; a longer GPIO0 hold didn't help). The
  boot-time update after a version change works on the same board, and `AT+ESP32_FLASH` works on board 1. Likely
  the GNSS/flasher uart0 handover on this board. Workaround: update via a version change (boot path).
- The `CO` slot LED is dark on Rev B until it gets a function.

## AHRS (t-0271)

The attitude for the GDL90 AHRS messages (ForeFlight 0x65/0x01 and Stratux 0x4C) used to be the LSM6DSV's SFLP
quaternion. The SFLP is gravity-referenced: in a coordinated turn the specific force stays on body Z, so it levels
the attitude mid-turn. It also pitches up on a takeoff roll.

What changed (`esp/main/winglet/peripherals/sensor_fusion.*`, `lsm6dsv.*`, vendored `peripherals/fusion/` = x-io Fusion
v1.3.3, MIT):

- **Sampling.** The IMU batches accel and gyro in its FIFO at 120 Hz. Accel/gyro ODR is now 120 Hz (was 7680 Hz), so
  the sensor's own filters band-limit the data.
- **Filter.** `SensorFusion::Update()` (main loop, unchanged call site) drains the FIFO and runs Fusion: a revised
  Mahony filter with gain 0.5, 10 deg acceleration rejection with a 10 s timeout, gyro overrange recovery, and gyro
  bias learning (FusionBias) only while stationary and GNSS speed < 2.5 m/s.
- **Turn compensation.** Before the accel correction, the kinematic acceleration of flying along the nose at the GNSS
  ground speed is removed. That is V x turn rate, horizontal and square to the nose; the turn rate is the gyro about
  the estimated vertical, low-passed with a 1 s time constant. The GNSS along-track acceleration is also removed, but
  only below a 2 deg/s turn rate. The accelerometer is low-passed at 2 Hz first.
- **GNSS input.** app_main passes the ground speed (`gnss_speed_kts` since t-0274; was the whole-knot
  `rx_position.speed_kts`) only when the position source is GNSS and available.
- **Output path.** Fusion's quaternion has the SFLP's conventions, so `body_mount`, the extractors, heading, GDL90
  output and settings are unchanged.
- **SFLP fallback.** The SFLP is still the source for Fusion's first 3 s after boot (the heading is then aligned to
  it), and whenever FIFO samples stop for 0.5 s. `Config::ahrs_enabled = false` restores the old behaviour.
- **Without GNSS** (indoors, no fix): no compensation. The filter is a standard AHRS that is correct on the ground and
  in straight flight, and rides through manoeuvres up to the 10 s rejection timeout. In a sustained turn it still
  levels out slowly, as before.

Known limits (t-0271; t-0275 below addresses all three):

- **Wind.** It uses ground speed, not airspeed. A 20 kt wind at 100 kt gives up to about 7 deg roll error at the
  downwind and upwind points of a 30 deg turn.
- **Roll-in/out.** Expect a 5-9 deg transient for about 3 s at roll-in and roll-out (the turn-rate filter lag).
- **Gyro bias.** The bias must be learned on the ground: leave the unit still for about 30 s after power-on. A unit
  powered on in flight keeps the raw bias (about 0.2 deg/s on board 2), which gives roughly bias x speed / g of roll
  error.

Conventions as implemented (unchanged; from `body_mount` with the Winglet standing upright, screen facing the pilot):

- `roll_deg` is positive for **left** wing down.
- The ForeFlight message gets `-roll_deg`, i.e. right wing down positive, which is correct.
- The Stratux/AvareX message gets `+roll_deg`. Check the bank direction in AvareX against a real bank.
- Pitch is positive nose up in both.

Validation:

- **Host harness** (synthetic flights through the unmodified `sensor_fusion.cpp`; see the t-0271 report). In sustained
  30 deg turns the mean roll error is 0.1-1.2 deg (max 2-4 deg), against 29-30 deg for a gravity-referenced filter.
  In a 45 deg standard-rate turn it is 0.1-0.7 deg mean (max 5-6 deg). Takeoff-roll pitch error is 6 deg max, against
  15 deg.
- **Board 2, rc253, lying flat.**
  - AHRS active at 115-120 samples/s (FIFO 117.35 Hz after the trim), no FIFO overruns in 20 min.
  - Cost 0.6-0.8 ms per main-loop call (worst 2.2 ms).
  - Main task 6.7 KB of 16 KB stack free.
  - "Up" within 0.07 deg of the SFLP's.
  - 16 min soak: tilt unchanged, heading 19.5-20.3 deg, 17/17 `AHRS` PASS.
  - IMU and MAG tests still pass at the new 120 Hz ODR.

`AT+WINGLET_TEST=AHRS[,s]` prints, once a second:

- the source in use (AHRS or SFLP), samples per second, FIFO overruns and the cost per call;
- AHRS vs SFLP roll/pitch, and the "up" vector and its angle to the SFLP's;
- Fusion's accelerometer error, the learned gyro bias, the GNSS speed in use, and the main task's free stack.

It is read-only and not part of ALL.

## AHRS improvements (t-0275)

The seven items of the t-0273 gap analysis, one commit each, same structure (`SensorFusion` is still the only entry
point; new tunables are `SensorFusion::Config` fields; vendored Fusion unmodified):

1. **Honest GDL90 output.** ForeFlight 0x65 heading = 0xFFFF unless the magnetometer heading is valid (the spec wants a
   heading, not a track; Stratux does the same). Stratux 0x4C heading = gyro heading slaved to the GNSS track (5 kt
   and up), else 0x7FFF. The attitude is flagged invalid (0x7FFF) after 4 s of uncompensated turning above 0.6 deg/s
   (no GNSS: the accelerometer levels the turn), while Fusion is in acceleration recovery, and for 10 s after.
   GNSS speed and track unchanged for 5 s while moving = stale (no compensation).
2. **Gyro bias.** Learned only at rest (VQF-style rest detector plus ArduPilot's |a| - 1 g test). With GNSS below
   2.5 m/s it is confirmed and saved to the ESP32 NVS (namespace `ahrs`, key `gyro_bias`; after 30 s of confirmed rest,
   at most every 10 min, only on a > 0.02 deg/s change) and restored at boot. Without GNSS it is provisional: kept
   within 0.3 deg/s of a saved bias, and reverted if the first fix shows > 12 m/s (it was learned in flight).
3. **Matched filters.** Accelerometer and kinematic acceleration go through the same 2 Hz low-pass; the lateral
   component is smoothed 2 s in the world frame (turbulence x V). The turn rate excludes roll about the nose.
4. **Wind.** ArduPilot's `estimate_wind` (Premerlani) on GNSS velocity and the gyro heading in turns; the
   compensation uses |V_ground - wind| once 2 samples are in (valid 15 min).
5. **GNSS dV reference.** DCM-style: the world-frame specific force over each fix interval, delayed one interval,
   against g + dV/T; low-gain (0.05) feedback through the gyro. dV along the air heading is also the along-track
   term (replaces the 2 s speed window).
6. **In-flight bias.** Mahony integral on the accelerometer residual (tilt axes) and GNSS track rate vs gyro heading
   rate (vertical), straight flight with GNSS only, +-0.5 deg/s, 0.5 deg/s per minute.
7. **0x4C extras.** Slip/skid, turn rate (gyro, + right) and G, as Stratux computes them, smoothed 0.5 s.

**Dependency:** GNSS speed and track reach the ESP32 only through the RP2040 status: track in `rx_position`, speed
in `gnss_speed_kts` (with its fraction; t-0274), both filled from the GNSS fix only when the receiver-position source
is GNSS (`adsbee.cc`, `esp32.cc`). With any other source the turn compensation, wind, dV reference, in-flight bias
and 0x4C heading are all off, and the attitude is flagged invalid in sustained turns. Boards with a GNSS module
default to the GNSS source after a settings reset (t-0274); a board reset under older firmware keeps its saved
LOWEST_AIRCRAFT until it is set to GNSS (`AT+RX_POSITION=GNSS`, `AT+SETTINGS=SAVE`).

Simulation (t-0271 harness extended; mean / max roll error, deg; t-0271 -> t-0275):

| Case | Before | After |
|---|---|---|
| 30 deg turn, 100 kt: roll-in / roll-out max | 7.2 / 6.0 | 1.5 / 2.5 |
| 30 deg turn, 10 / 20 / 30 kt wind, max once the wind is known | 4.6 / 7.6 / 10.3 | 2.0 / 2.1 / 2.0 |
| Skidding turn max | 5.7 | 1.8 |
| Take-off roll pitch max | 6.0 | 2.4 |
| Slow turn before the fix, error after the fix | 3.5 | 1.3 (1.1 with a saved bias) |
| 30 deg turn without GNSS | 28 deg, reported valid | 28 deg, reported invalid |

Remaining limits: the first turn of a flight has the ground-speed error until the wind is known (about 15-20 s);
without GNSS a slow turn on a unit that has never saved a bias is still learned as bias until the first fix (then
reverted); the 1 Hz whole-knot GNSS limits the dV reference, so its gain is low.

`AT+WINGLET_TEST=AHRS` now also prints the rest/bias state (confirmed or provisional, NVS saves), the in-flight bias,
the wind and airspeed, the dV reference error, and the 0x4C slip/turn/G, plus "attitude valid/INVALID".

## Resolved questions (Jason, 2026-11-13)

- R5 6.8 kΩ on the BLB01 LNA supply is intentional.
- TF PUSH card detect is active-low (as implemented).
- 706292 charge voltage is 4.2 V (Rev A values kept: Chem B, 4.2 V).
- The "CO" status LED slot is an aux LED on Rev B, function to be defined later. It is off on Rev B.
- Front light at full brightness during ESP32 boot is acceptable.

## Notes

- Rev A/B selection depends on the part code's revision letter. Rev B boards must be provisioned with a
  `B` there, or they run with Rev A wiring.
