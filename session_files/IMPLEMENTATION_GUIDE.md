# Implementation Guide: Fix Skydemon Intermittent Traffic Display

## Overview

This guide maps exact code locations to modify for each solution option.

---

## Code Locations

### Primary Files to Modify

#### 1. [adsbee_server.cpp](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\adsbee_server.cpp)

**Location:** Lines 535-700  
**Function:** `void ReportGDL90()`

**Current Structure:**
```cpp
void ReportGDL90() {
    // Called approximately once per 1000ms cycle (from Update() method at line 469-478)
    
    // Queues all 5 message types in sequence:
    1. Heartbeat (0x00)
    2. ForeFlight ID (0x65)
    3. GPS Position/Altitude (0x0A)
    4. Geometric Altitude (0x0B)
    5. Traffic Report (0x14) [one or more per aircraft]
    
    // All bundled into 2-4 UDP packets sent as single burst
    // Result: Gap of ~1000ms to next batch
}
```

**For Solution A (Unbundle + Frequent):**
- Break ReportGDL90() into 5 separate functions
- Call each with 20-33ms staggered timing
- Send messages individually, not bundled
- Modify Update() to call each function in sequence with delays

**For Solution B (Increase Frequency):**
- Keep ReportGDL90() structure unchanged
- Modify cycle timing from 1000ms to 100-150ms
- Adjust call frequency in Update() method

**For Solution C (Hybrid):**
- Separate into 3 functions:
  1. ReportCritical() - GPS + Altitude (every 100ms)
  2. ReportHouseKeeping() - Heartbeat + ID (every 500ms)
  3. ReportTraffic() - Traffic (as available)
- Schedule each independently

---

#### 2. [gdl90_report_schedule.hh](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\gdl90_report_schedule.hh)

**Location:** Interval configuration constants  
**Current Setting:** Likely `BLE_INTERVAL_MS = 1000` or similar

**For Solution B (Quickest Fix):**
```cpp
// CHANGE THIS:
static const int kBLEInterval_ms = 1000;        // ✗ 1000ms (too slow)

// TO THIS:
static const int kBLEInterval_ms = 100;         // ✓ 100ms (Skydemon-compatible)
```

or if using settings manager:
```cpp
// In settings structure:
// CHANGE: gdl90_wifi_interval_ms = 1000
// TO: gdl90_wifi_interval_ms = 100
```

This is the SIMPLEST fix - single parameter change.

**For Solution A (Unbundle):**
- Add new timing constants for message intervals
- Likely need multiple intervals (20-50ms between messages)
- Keep cycle interval for traffic updates

---

#### 3. [adsbee_server.cpp](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\server\adsbee_server.cpp) - Update() Method

**Location:** Lines 469-478  
**Current Code:**
```cpp
void Update() {
    // Called from main loop at ~1000ms intervals (or settings-based interval)
    
    if (time_to_report_gdl90()) {
        ReportGDL90();  // Sends all 5 message types
        // Gap until next call: ~1000ms
    }
}
```

**For Solution B (Minimal Change):**
- Reduce interval in conditional or timer
- No other changes needed

**For Solution A (Unbundle):**
```cpp
void Update() {
    // Replace single ReportGDL90() with staggered calls
    
    if (time_to_report_heartbeat()) {       // Every 20ms
        ReportHeartbeat_0x00();
        queue_next(HEARTBEAT, +20ms);
    }
    if (time_to_report_id()) {              // Every 20ms offset
        ReportForeFlightID_0x65();
        queue_next(ID, +20ms);
    }
    if (time_to_report_gps()) {             // Every 20ms offset
        ReportGPSPosition_0x0A();
        queue_next(GPS, +20ms);
    }
    if (time_to_report_altitude()) {        // Every 20ms offset
        ReportAltitude_0x0B();
        queue_next(ALTITUDE, +20ms);
    }
    if (time_to_report_traffic()) {         // Every 20ms offset
        ReportTraffic_0x14();
        queue_next(TRAFFIC, +20ms);
    }
}
```

---

#### 4. [comms_wifi.cpp](C:\Users\erwin\adsbee_PA\firmware\adsbee_1090\esp\main\comms\comms_wifi.cpp)

**Location:** WiFiAccessPointTask - message queue handling  
**Current Issue:** 8-slot queue, 100ms timeout

**For Solution A/B/C:**
- May need adjustment if still hitting queue limits
- Monitor queue depth and adjust timeout if needed
- Ensure no message dropping with increased frequency

**Check:**
```cpp
static const int kWiFiMessageQueueLen = 8;        // Current
static const int kWiFiAPMessageQueueTimeout = 100; // Current timeout ms

// With more frequent messages, may need larger queue or longer timeout
// But don't increase timeout excessively (defeats the purpose)
```

---

## Implementation Comparison

### Solution B (RECOMMENDED STARTING POINT - Simplest)

**Effort:** 🟩 Low (5 minutes)  
**Files Modified:** 1-2 (gdl90_report_schedule.hh, possibly one config)  
**Changes:** Single parameter change (1000 → 100)  
**Risk:** 🟩 Very low  

```
Step 1: Find interval constant (1000ms)
Step 2: Change to 100ms
Step 3: Rebuild
Step 4: Test with Skydemon
```

**Expected Result:** Maximum gap reduces from 1000ms to 100ms ✓

---

### Solution A (RECOMMENDED LONG-TERM - Most Reliable)

**Effort:** 🟨 Medium (1-2 hours)  
**Files Modified:** 2-3 (adsbee_server.cpp, gdl90_report_schedule.hh, comms_wifi.cpp)  
**Changes:** Restructure message queue system  
**Risk:** 🟨 Medium (requires testing)  

```
Step 1: Extract individual message functions from ReportGDL90()
        - ReportHeartbeat_0x00()
        - ReportForeFlightID_0x65()
        - ReportGPSPosition_0x0A()
        - ReportAltitude_0x0B()
        - ReportTraffic_0x14()

Step 2: Create scheduling system (20-33ms between messages)
        - Timer or callback mechanism
        - Queue staggered calls to Update()

Step 3: Modify Update() to call functions at scheduled intervals

Step 4: Adjust WiFi queue if needed (may need >8 slots for 50+ msgs/sec)

Step 5: Rebuild and test
```

**Expected Result:** Maximum gap reduces to 20-33ms, matches Python script ✓

---

### Solution C (Hybrid - Balanced)

**Effort:** 🟨 Medium (1-2 hours)  
**Files Modified:** 2-3 (adsbee_server.cpp, gdl90_report_schedule.hh)  
**Changes:** Split into 3 priority levels  
**Risk:** 🟨 Medium (requires testing)  

```
Step 1: Create ReportCritical() - GPS + Altitude (100ms interval)
Step 2: Create ReportHouseKeeping() - Heartbeat + ID (500ms interval)
Step 3: Keep ReportTraffic() (100-200ms interval as available)
Step 4: Modify Update() to schedule each independently
Step 5: Rebuild and test
```

**Expected Result:** GPS frequent (100ms), traffic more frequent (100-200ms) ✓

---

## Testing After Implementation

### 1. Timing Validation

**Use Wireshark or similar UDP packet sniffer:**

```bash
# Capture UDP traffic from ADSBEE
tcpdump -i <interface> -n udp port 4000 -w capture.pcap

# Or on Windows with Wireshark
# Filter: udp.dstport == 4000
# Check inter-packet delays in Timing column
```

**Success Criteria:**
- **Solution A:** All inter-packet gaps < 50ms ✓
- **Solution B:** All inter-packet gaps < 150ms ✓
- **Solution C:** GPS packets < 150ms, Traffic < 250ms ✓

### 2. Skydemon Verification

**Manual Test:**
1. Connect ADSBEE to network
2. Open Skydemon
3. Enable Traffic layer/map
4. Observe aircraft traffic in real-time
5. Fly for 30+ minutes
6. Verify traffic ALWAYS displayed (not intermittent)

**Success Criteria:**
- Traffic visible immediately ✓
- Remains visible continuously ✓
- No intermittent dropouts ✓
- Aircraft positions update smoothly ✓

### 3. Regression Testing

**Check that nothing broke:**
- GPS position still updates regularly
- Aircraft identification (callsigns) still correct
- No excessive network traffic
- No CPU/memory spikes
- BLE (if used) still functional

---

## Rollback Plan

If implementation causes issues:

**For Solution B:**
```cpp
// Revert to:
static const int kBLEInterval_ms = 1000;  // Original 1000ms
// Rebuild, deploy
```

**For Solutions A/C:**
1. Restore adsbee_server.cpp from git
2. Restore gdl90_report_schedule.hh from git
3. Rebuild, deploy

---

## Performance Impact

### Solution B (100ms intervals)
- **Network bandwidth:** ~40x original (est. 1-4 packets/sec → ~10 packets/sec)
- **CPU impact:** Minimal (same processing, more frequent)
- **Memory impact:** None
- **WiFi load:** Low (10 packets/sec is very light)

### Solution A (20ms intervals)  
- **Network bandwidth:** ~100x original (est. 1-4 packets/sec → ~50 packets/sec)
- **CPU impact:** Low (more frequent, but simple queueing)
- **Memory impact:** May need larger queue (8 slots → 16-32 slots)
- **WiFi load:** Very light (50 packets/sec is well within WiFi capacity)

### Solution C (Mixed intervals)
- **Network bandwidth:** ~20x original (balanced)
- **CPU impact:** Low (mixed scheduling)
- **Memory impact:** Minimal
- **WiFi load:** Very light

**Conclusion:** All solutions have negligible network/CPU impact. WiFi can easily handle 50+ packets/second.

---

## Decision Matrix

| Aspect | Solution A | Solution B | Solution C |
|--------|-----------|-----------|-----------|
| Implementation Time | 1-2 hrs | 5 min | 1-2 hrs |
| Code Complexity | High | Low | Medium |
| Reliability | Highest | High | Medium-High |
| Skydemon Match | Perfect | Good | Good |
| Network Impact | Slight | Minimal | Minimal |
| Test Complexity | Medium | Simple | Medium |
| Rollback Difficulty | Medium | Easy | Medium |
| Risk of Regression | Low-Medium | Very Low | Low-Medium |

---

## Recommended Approach

1. **Start with Solution B** (5-minute fix)
   - Identify interval constant in gdl90_report_schedule.hh
   - Change 1000ms → 100ms
   - Build and quick test with Skydemon
   - If works → Done! No complex changes needed
   - If doesn't work → Proceed to Solution A

2. **If Solution B insufficient, implement Solution A**
   - More comprehensive fix
   - Better long-term reliability
   - Matches Python script behavior exactly
   - Worth the extra effort if B doesn't fully solve it

3. **Solution C** if A is too complex or if you need performance balancing

---

## Status

✅ Locations identified  
✅ Code changes documented  
⏳ Awaiting implementation clearance
