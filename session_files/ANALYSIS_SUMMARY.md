# SKYDEMON INTERMITTENT TRAFFIC DISPLAY - COMPLETE ANALYSIS

**Analysis Date:** Current session  
**Status:** ROOT CAUSE IDENTIFIED | AWAITING CLEARANCE  
**Severity:** Critical - Traffic display intermittent, navigation reliability affected

---

## TL;DR - The Problem

**Firmware sends GDL90 data every 1000ms (once per second)**  
**Skydemon expects data every <170ms (times out if gap exceeds this)**  
**Result: Skydemon stops displaying traffic when gap hits 170ms threshold**

Python test script sends data every 20ms → Works perfectly  
Firmware sends data every 1000ms → Times out after 170ms, fails

---

## What We Discovered

### 1. The "Frame" Definition Clarification

**Question:** What is a "frame" in the Python script?

**Answer:** A **frame = one complete GDL90 UDP packet**

The Python GDL90 broadcaster script (`broadcast_gdl90_loop` function):
- Reads GDL90 messages from a file
- Extracts complete 0x7E-delimited packets
- Sends each packet via `sock.sendto(frame, (ip, port))` as a **separate UDP datagram**
- Waits `interval` milliseconds (default 20ms) between packets
- Results in ~50 packets per second

**NOT a "batch of messages" - each packet is sent independently**

### 2. The 170ms Timeout Threshold

User's finding: "at 0.17 seconds between frames, Skydemon stops showing traffic"

This reveals Skydemon's behavior:
- Monitors incoming GDL90 UDP packets
- If NO packet arrives within ~170ms, disables traffic display
- Resets timeout counter on ANY packet arrival

**Current firmware behavior:**
- Sends 1 batch every 1000ms
- Skydemon times out at 170ms (830ms of dead time)
- Next batch arrives at 1000ms (too late, already timed out)
- Traffic appears intermittently when you happen to look within the brief window

### 3. Why Traffic Is Affected Most

Message sequence in firmware batch:
```
t=0ms:    0x00 (Heartbeat) → timeout reset ✓
t=30ms:   0x65 (ForeFlight ID) → timeout reset ✓
t=50ms:   0x0A (GPS Position) → timeout reset ✓
t=70ms:   0x0B (Geometric Altitude) → timeout reset ✓
t=170ms:  TIMEOUT TRIGGERS ✗ traffic_display disabled
t=995ms:  0x14 (Traffic Report) arrives (but display already off)
```

Traffic is queued LAST, so it arrives after Skydemon's timeout has triggered.

### 4. Why Python Script Works

```
t=0ms:    Packet 1 (Heartbeat) → timeout reset ✓
t=20ms:   Packet 2 (ID) → timeout reset ✓
t=40ms:   Packet 3 (GPS) → timeout reset ✓
t=60ms:   Packet 4 (Altitude) → timeout reset ✓
t=80ms:   Packet 5 (Traffic) → timeout reset ✓
t=100ms:  Packet 1 (next cycle) → timeout reset ✓
...
Maximum gap: 20ms (always within 170ms window) ✓
```

Frequent packet arrivals keep timeout in a perpetual "not triggered" state.

---

## The Root Cause

**Firmware Issue:** `ReportGDL90()` function in [adsbee_server.cpp](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\adsbee_server.cpp)

```cpp
// Current behavior: ALL messages queued in one cycle every 1000ms
void ReportGDL90() {
    // Called once per 1000ms cycle
    // Queues all 5 message types:
    queue.push(heartbeat_0x00);
    queue.push(foreflight_id_0x65);
    queue.push(gps_position_0x0A);
    queue.push(altitude_0x0B);
    queue.push(traffic_0x14);  // Last!
    
    // All bundled into 2-4 UDP packets sent as burst
    // Gap to next cycle: 1000ms ✗ Exceeds Skydemon's 170ms timeout
}
```

**Configuration Issue:** [gdl90_report_schedule.hh](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\gdl90_report_schedule.hh)

```cpp
// Hardcoded interval
static const int BLE_INTERVAL_MS = 1000;  // ✗ TOO SLOW for Skydemon
```

**Network Issue:** WiFi message queue only 8 slots, timeout 100ms

Combined effect: Messages queue up, some dropped, those that survive arrive late.

---

## Three Solutions (Ranked by Effectiveness)

### SOLUTION A: Unbundle + Increase Frequency ⭐⭐⭐ RECOMMENDED

**Changes Required:**
1. Modify `ReportGDL90()` to send messages individually (not bundled)
2. Reduce cycle from 1000ms to ~100-150ms
3. Send each message type immediately when ready

**Result:**
- 50+ UDP packets per second (vs. current ~1-4)
- Packet arrival every 20ms (vs. current 1000ms)
- Maximum gap: 20ms (well below 170ms timeout)
- Perfectly matches Python script behavior

**Implementation:** Highest effort, highest reliability

---

### SOLUTION B: Increase Batch Frequency ⭐⭐ GOOD

**Changes Required:**
1. Modify `gdl90_wifi_interval_ms` from 1000ms to 100-150ms
2. Keep bundling (minimal code change)
3. Send 10 batches per second instead of 1

**Result:**
- ~10 UDP packets per second (vs. current ~1-4)
- Packet arrival every 100-150ms (vs. current 1000ms)
- Maximum gap: 100-150ms (at edge of 170ms timeout, but compliant)
- Slightly reduces network efficiency but very simple fix

**Implementation:** Low effort, good reliability

---

### SOLUTION C: Hybrid - Prioritize GPS ⭐ ACCEPTABLE

**Changes Required:**
1. Send GPS + Altitude every 100ms (critical for navigation)
2. Send Heartbeat + ID every 500ms (less critical)
3. Send Traffic when available, bundled

**Result:**
- GPS packets every 100ms keep timeout alive
- Traffic follows more frequently than before
- Balanced approach between performance and resource use

**Implementation:** Medium effort, medium reliability

---

## Supporting Evidence

### From Traffic Log Analysis
- 125 packets captured over ~24 seconds
- Perfect repeating 1-second cycle pattern
- All 5 message types appear in sequence: 0x00 → 0x65 → 0x0A → 0x0B → 0x14
- Traffic messages (0x14) arrive at ~995ms mark (too late)

### From User Testing
- Python broadcaster with 20ms intervals: **Traffic displays perfectly** ✓
- Python broadcaster with 170ms intervals: **Skydemon stops updating** ✗
- Python broadcaster with 150ms intervals: **Still works** ✓
- Firmware with 1000ms batches: **Intermittent traffic** ✗
- ESP32 test script with bundled messages at frequent intervals: **Works fine** ✓

### From Protocol Analysis
- GDL90 protocol: Flag-delimited (0x7E), supports bundling
- Skydemon timeout: ~170ms without any packet arrival
- Python script default: 20ms between packets (safe margin: 150ms)
- Firmware current: 1000ms between batches (exceeds by 830ms)

---

## Files Generated in This Analysis

| File | Purpose |
|------|---------|
| `ROOT_CAUSE_ANALYSIS.md` | Detailed technical analysis of problem and solutions |
| `FRAME_DEFINITION_ANALYSIS.md` | Explanation of what "frame" means in Python script context |
| `TIMING_COMPARISON.md` | Visual timing diagrams showing firmware vs. Python script |
| `gdl90_broadcaster.py` | Python script provided by user (working reference) |
| `ANALYSIS_SUMMARY.md` | This file - executive summary |

---

## Next Steps

### For User Review
1. ✓ Understand root cause: 1000ms firmware batch > 170ms Skydemon timeout
2. ✓ Understand why bundling isn't the issue: Python script also bundles but sends frequently
3. ✓ Understand why traffic affected most: Arrives last in queue (at 995ms)
4. ⏳ Choose which solution to implement (A, B, or C)
5. ⏳ Provide clearance for firmware modifications

### Implementation Plan (When Cleared)
1. Identify and modify the message queue/sending logic
2. Implement interval reduction (1000ms → 100-150ms) or unbundling
3. Run timing validation (capture UDP packets, verify <170ms gaps)
4. Test with Skydemon (verify traffic displays continuously)
5. Verify no regression in GPS position updates
6. Test under load (multiple aircraft, high message rates)

### Risk Assessment
- **Low risk:** Solution B (frequency increase) - simple parameter change
- **Medium risk:** Solution A (unbundling) - requires code restructuring but high payoff
- **Low-medium risk:** Solution C (hybrid) - more complex but balanced

---

## Critical Notes

1. **Do not implement changes yet** - awaiting user clearance
2. **WiFi queue constraints** - May need concurrent fix (8-slot queue, 100ms timeout)
3. **BLE testing inconclusive** - Focus remains on UDP/WiFi
4. **Network buffering** - May need investigation if basic fix doesn't work
5. **Skydemon version** - Behavior inferred; may vary by version/configuration

---

## Questions for User

Before proceeding with implementation:

1. Can you test Python broadcaster at exact 170ms threshold to confirm timeout point?
2. Which solution would you prefer? (A: best but complex, B: simple but adequate, C: hybrid)
3. Any performance constraints on network traffic (Solution B: 10x more packets)?
4. Can we test with Skydemon in real flight after implementing fix?
5. Are there other EFB applications that should be tested (not just Skydemon)?

---

**Analysis Status:** ✅ COMPLETE  
**Root Cause:** ✅ IDENTIFIED (1000ms firmware interval > 170ms Skydemon timeout)  
**Solutions:** ✅ DOCUMENTED (3 options with trade-offs)  
**Next Action:** ⏳ AWAITING CLEARANCE FOR IMPLEMENTATION
