# Root Cause Analysis: Skydemon Intermittent Traffic Display

## Executive Summary

**Problem:** Skydemon EFB application intermittently fails to display aircraft traffic from ADSBEE_PA RC11 firmware, while ESP32 test sender works reliably.

**Root Cause:** Firmware batches all GDL90 message types together and sends every 1000ms. Skydemon has a ~170ms timeout for receiving any GDL90 packet. Since firmware sends only once per second, Skydemon times out at 170ms and stops displaying traffic until the next batch arrives at ~995ms.

**Key Finding:** Python test script sends frames at 20ms intervals (not 1000ms). The term "frame" means **individual UDP packet**, not batch of messages.

**Solution:** Unbundle messages so each is sent separately at ~20ms intervals, keeping packet rate above 50/second to maintain Skydemon's timeout reset.

---

## Problem Definition

### Observed Behavior
- **Firmware output:** Traffic appears intermittently, often not at all
- **ESP32 test script:** Traffic appears reliably and consistently
- **Skydemon behavior:** Stops showing traffic after a few seconds of operation
- **GPS position:** Updates regularly (less affected than traffic)
- **Traffic messages:** Arrive but are not displayed reliably

### User Investigation
1. User noticed traffic bundles in GDL90 stream (message type 0x14)
2. Analyzed timing and found 1000ms cycle between batches
3. Tested various message types (ID 0x65) - worked fine
4. Tested ESP32 sending bundled messages - worked fine
5. **Key discovery:** Python script test sender, with 170ms frame interval threshold, matches Skydemon's timeout behavior

---

## Technical Analysis

### Firmware Message Sending Pattern (ReportGDL90)

**Current Implementation:**
```
Every 1000ms (cycle):
  Queue all 5 message types:
  - 0x00 Heartbeat (position valid, ADS-B/uplink counts)
  - 0x65 ForeFlight ID (device identification)
  - 0x0A Ownship Position/Altitude (GPS coordinates, barometric alt)
  - 0x0B Ownship Geometric Altitude (WGS-84 altitude)
  - 0x14 Traffic Report (position, velocity, callsign per aircraft)

  All bundled into 2-4 UDP packets, sent as single burst
  
  Result:
  - GPS available at ~100ms into cycle (OK)
  - Traffic available at ~995ms into cycle (TOO LATE)
  - Next batch arrives at ~1000ms cycle end
  - Gap to next batch: 1000ms (5.8x Skydemon timeout)
```

**Current Code Location:**
- [adsbee_server.cpp:535-700](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\adsbee_server.cpp) - ReportGDL90() function
- [gdl90_report_schedule.hh](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\gdl90_report_schedule.hh) - Hardcoded 1000ms BLE interval

### Python Test Script (broadcast_gdl90_loop)

**Working Implementation:**
```
Every 20ms (default, user-configurable):
  Send exactly ONE GDL90 frame via UDP
  
  Frames extracted from input file:
  - Each frame is complete 0x7E-delimited packet
  - Sent individually via sock.sendto(frame, (ip, 4000))
  - 20ms delay between frames (user can adjust)
  
  Result:
  - 50 packets/second sent over UDP
  - Skydemon receives packet every 20ms
  - Maximum gap: 20ms (always within 170ms timeout)
  - Traffic display: Remains enabled continuously
  
  Pseudo-timing:
    t=0ms:    Frame 1 (Heartbeat) → sock.sendto() → sleep 20ms
    t=20ms:   Frame 2 (ID) → sock.sendto() → sleep 20ms
    t=40ms:   Frame 3 (GPS) → sock.sendto() → sleep 20ms
    t=60ms:   Frame 4 (Altitude) → sock.sendto() → sleep 20ms
    t=80ms:   Frame 5 (Traffic) → sock.sendto() → sleep 20ms
    t=100ms:  Frame 1 (Heartbeat, next cycle) → sock.sendto() → sleep 20ms
    ...
```

**Code Location:**
- User-provided Python script: broadcast_gdl90_loop() function
- Key parameter: `interval: float = 0.02` (default 20ms between frames)

---

## Skydemon Timeout Mechanism

### Observed Timeout Behavior

```
Finding: "at 0.17 seconds between frames, Skydemon stops showing traffic"

Analysis:
  170ms = 0.17 seconds
  = Skydemon's GDL90 packet receive timeout threshold
  
Implications:
  - Any UDP packet arrival resets timeout counter
  - If no packet arrives within 170ms, traffic display disabled
  - GPS position (0x0A) may remain displayed longer (separate timeout?)
  - Traffic requires continuous packet stream
```

### Firmware vs. Timeout Comparison

```
Firmware packets:
  Batch 1: t=0-100ms (bundled messages)
  Batch 2: t=1000-1100ms (bundled messages)
  Gap: 1000ms ✗ FAR exceeds 170ms timeout

Result timeline:
  t=0ms:     Batch 1 arrives → timeout resets, display enabled
  t=100ms:   Last packet of Batch 1 sent
  t=170ms:   TIMEOUT TRIGGERS ✗ traffic_display = disabled
  t=995ms:   Traffic message arrives (but display already disabled)
  t=1000ms:  Batch 2 arrives → timeout resets again
  t=1170ms:  TIMEOUT TRIGGERS AGAIN ✗
  
Pattern repeats every 1000ms with 830ms of disabled display
```

---

## Why Bundling Doesn't Help

User tested: "ESp sending bundled traffic messages works well with skydemon"

**Why this works:**
- ESP32 test script has frequency control
- Even if bundling 2-4 messages per packet, can still send at 20ms intervals
- Sends 50 packets/second total (not 50 single-message packets, but frequent bundles)
- Key difference: **Frequency of UDP packet arrival** (every 20ms), not message granularity

**Firmware problem:**
- Bundles messages AND waits 1000ms between batches
- Gets worst of both worlds: low frequency + bundled messages
- Solution: Either unbundle (send frequently) OR bundle but send more frequently

---

## Why BLE Seemed More Reliable Initially

User noted: "BLE was tested by me. it isn't [intermittent]"

**Hypothesis:**
- BLE advertising frames may have different timing/buffering
- Or BLE testing was brief enough to avoid timeout pattern
- Different protocol stack (BLE vs. WiFi) may have different packet handling
- User now clarifies: "BLE isnt intermittent either, it is untested"

**Conclusion:** BLE testing inconclusive; WiFi (UDP) is the focus.

---

## Network Layer Issues

### WiFi Queue Constraints (Existing Issue)

From prior investigation:
- WiFi AP message queue: 8 slots only (`kWiFiMessageQueueLen = 8`)
- Queue timeout: 100ms (`kWiFiAPMessageQueueTimeout = 100`)
- 5 message types bundled = likely queue overflow under load

This exacerbates the timeout problem:
1. All 5 messages queued at once
2. Queue fills (8 slots, 5 message types = 3 slots for traffic)
3. Some traffic messages may not make it to UDP layer
4. Those that do arrive late (at ~995ms, end of cycle)

---

## Critical Path to Fix

### Step 1: Increase UDP Packet Frequency
**Current:** ~1-4 packets/second (bundled batches at 1000ms intervals)  
**Target:** 30-50 packets/second (unbundled at 20-33ms intervals)

This alone restores Skydemon communication within 170ms timeout window.

### Step 2: Unbundle Messages (If Step 1 Insufficient)
**Current:** 2-4 message types per UDP packet  
**Target:** 1 message type per UDP packet

Reduces queue contention and simplifies timing.

### Step 3: Prioritize GPS Position
**Current:** GPS arrives ~100ms, Traffic ~995ms  
**Target:** GPS every 50-100ms, Traffic every 100-200ms

Ensures navigation data (most critical) is prioritized.

---

## Recommended Solutions (Ranked)

### Solution A: Unbundle + Fast Send (Best - Matches Python Script)
```
Changes:
- Modify ReportGDL90() to send each message immediately
- Remove bundling logic
- Send to WiFi queue with minimal delay between messages
- Reduce cycle from 1000ms to 100-150ms per complete sequence

Timing: 
  0ms:   Send 0x00 (Heartbeat)
  20ms:  Send 0x65 (ID)
  40ms:  Send 0x0A (GPS)
  60ms:  Send 0x0B (Altitude)
  80ms:  Send 0x14 (Traffic) × N aircraft
  100ms: Repeat
  
Result: 50 packets/second, perfectly matches Python script
Skydemon timeout: Packet every 20ms, timeout every 20ms, display always enabled ✓
```

### Solution B: Reduce Batch Interval (Good - Minimal Changes)
```
Changes:
- Change gdl90_wifi_interval_ms from 1000ms to 100-150ms
- Keep bundling (2-4 messages per batch)
- Send 10 batches per second instead of 1

Timing:
  0-50ms:   Batch 1 (all 5 message types)
  100-150ms: Batch 2 (all 5 message types)
  200-250ms: Batch 3 (all 5 message types)
  ...
  
Result: Maximum gap 100-150ms (below 170ms timeout)
Skydemon timeout: Packet every 100-150ms, timeout every 100-150ms, display enabled ✓
Trade-off: 10x more network traffic, but still manageable
```

### Solution C: Hybrid - Prioritize GPS
```
Changes:
- Send GPS + Altitude (0x0A, 0x0B) every 100ms
- Send Heartbeat + ID (0x00, 0x65) every 500ms
- Send Traffic (0x14) as available, bundled

Result: GPS keeps timeout alive (every 100ms), traffic follows
Skydemon timeout: GPS packets every 100ms reset timeout, traffic arrives more frequently
Trade-off: Complex scheduling, but balanced resource use
```

---

## Validation Approach

After implementing fix:

1. **Timing test:**
   - Capture UDP packets with Wireshark/tcpdump
   - Measure inter-packet delay
   - Verify no gap exceeds 170ms

2. **Skydemon test:**
   - Connect ADSBEE to network
   - Open Skydemon, enable traffic layer
   - Verify traffic displays continuously (not intermittently)
   - Fly for 30+ minutes to test sustained operation

3. **Python script validation:**
   - Run Python broadcaster at 20ms interval
   - Confirm Skydemon shows traffic
   - Run at 150ms, 170ms, 200ms intervals
   - Verify 170ms is true threshold

4. **Traffic message counts:**
   - Use Python script to count GDL90 message types per second
   - Should reach 50/sec (Solution A) or 10/sec (Solution B)
   - Current firmware: ~1/sec

---

## Decision Point

**Before Making Changes:**

User explicitly stated: "Do not change anything until I ask you to, once you have clearance for a build you have that freedom, but not now, we have to think first"

✓ Analysis complete  
✓ Root cause identified (1000ms batch interval vs. 170ms Skydemon timeout)  
✓ Solution options documented  
⏳ Awaiting user clearance to implement

---

## References

- [FRAME_DEFINITION_ANALYSIS.md](C:\Users\erwin\adsbee_PA\session_files\FRAME_DEFINITION_ANALYSIS.md) - Detailed explanation of "frame" term
- [TIMING_COMPARISON.md](C:\Users\erwin\adsbee_PA\session_files\TIMING_COMPARISON.md) - Visual timing diagrams
- [trafficlog.log](C:\Users\erwin\Desktop\trafficlog.log) - Original traffic dump showing 1000ms cycle
- [adsbee_server.cpp](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\adsbee_server.cpp) - ReportGDL90() function (lines 535-700)
- [gdl90_report_schedule.hh](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\gdl90_report_schedule.hh) - Interval configuration
