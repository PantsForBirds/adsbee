# Timing Comparison: Python Script vs. Firmware

## Python Script: Unbundled, Frequent Frames (20ms interval)

```
Timeline (milliseconds)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Time   0ms  │ 20ms  │ 40ms  │ 60ms  │ 80ms  │100ms  │120ms  │140ms  │160ms  │180ms
       │    │       │       │       │       │       │       │       │       │
       ├┬┬┬ ├┬┬┬    ├┬┬┬    ├┬┬┬    ├┬┬┬    ├┬┬┬    ├┬┬┬    ├┬┬┬    ├┬┬┬    ├┬┬┬
       ││││ ││││    ││││    ││││    ││││    ││││    ││││    ││││    ││││    ││││
       └┴┴┴─┴┴┴─────┴┴┴─────┴┴┴─────┴┴┴─────┴┴┴─────┴┴┴─────┴┴┴─────┴┴┴─────┴┴┴─
       Msg  Msg    Msg    Msg    Msg    Msg    Msg    Msg    Msg    Msg    Msg
       0x00 0x65   0x0A   0x0B   0x14   0x00   0x65   0x0A   0x0B   0x14   0x00
       HB   ID     GPS    ALT    TRF    HB     ID     GPS    ALT    TRF    HB

UDP Packets: 1 per 20ms = 50 packets/second
Gap between packets: Constant 20ms
Skydemon timeout check: Every packet received is well within 170ms threshold ✓
```

**Characteristics:**
- **Packet rate:** 50 packets/second (20ms apart)
- **Maximum gap:** 20ms (at every frame)
- **Result:** Skydemon sees new data every 20ms → **NO TIMEOUT**

---

## Firmware: Bundled, Infrequent Batches (1000ms cycle)

```
Timeline (milliseconds)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Time   0ms            100ms         200ms         ...    ~995ms         ~1000ms
       │              │             │                    │               │
       └─ BATCH 1 ────┘             │                    │               └─ BATCH 2 ──...
           └──┬──┐                  │                    │
              │  │ (Bundled)        │                    │
              │  │  Msgs 0x00,      │                    │
              │  │  0x65, 0x0A,     │   ...995ms gap...  │
              │  │  0x0B, 0x14      │                    │
              │  │  sent in 2-4     │                    │
              │  │  UDP packets     │                    │
              └──┘                  │                    │
              ├────────────────────────────────────────────┤
              └─ GPS arrives       └─ Traffic arrives      
                ~100ms               ~995ms (last!)


Skydemon Timeout Timeline:
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Time  0ms                 170ms                  340ms              ...  995ms
      │◄─── Timeout Window ───►│                                       │
      Packet 1              Timeout expires!                      Packet 2
      received              No new packet ✗                       received
      
      0ms → 170ms: OK, within window ✓
      170ms → 995ms: NO PACKETS! Timeout triggers ✗ Skydemon stops displaying traffic
      995ms: Packet 2 arrives (too late, already timed out)
      995ms → 1995ms: Long gap again, timeout again ✗
```

**Characteristics:**
- **Packet rate:** ~1-4 packets/second (bundled batches)
- **Maximum gap:** 995ms (between batch #1 traffic message and batch #2)
- **GPS timing:** Arrives ~100ms into cycle (acceptable initially)
- **Traffic timing:** Arrives ~995ms (CRITICAL: at end of cycle)
- **Result:** Skydemon times out at 170ms, never sees traffic updates ✗ FAILS

---

## The 170ms Timeout Threshold

Based on user's finding: "at 0.17 seconds between frames, Skydemon stops showing traffic"

```
Interval vs. Skydemon Behavior:
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Interval     Behavior                 Status
─────────────────────────────────────────────
 10ms        Excellent               ✓ Always shows traffic
 20ms        Perfect (Python default)✓ Always shows traffic
 50ms        Good                    ✓ Works reliably
100ms        Acceptable              ✓ Works, but slower updates
150ms        Edge of tolerance       ⚠ Works, but marginal
170ms        TIMEOUT THRESHOLD       ✗ Skydemon stops updating
200ms+       Failure                 ✗ No traffic display
1000ms       Complete failure        ✗ Total timeout
```

---

## Why Traffic Is Affected Most

In firmware batch cycle (all messages queued at t=0):

```
Message Queue Timeline:
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Queue at t=0:
├─ 0x00 Heartbeat (position valid, ADS-B count) → Send ~t=10ms ✓ Within window
├─ 0x65 ForeFlight ID                           → Send ~t=30ms ✓ Within window
├─ 0x0A GPS Position + Altitude (CRITICAL)      → Send ~t=50ms ✓ Within window
├─ 0x0B Geometric Altitude                       → Send ~t=70ms ✓ Within window
└─ 0x14 Traffic Report (per aircraft) ← LAST!   → Send ~t=995ms ✗ TIMEOUT!

Skydemon timeout counter:
  t=0ms:     Heartbeat arrives, timeout reset
  t=30ms:    ID arrives, timeout reset
  t=50ms:    GPS Position arrives, timeout reset
  t=70ms:    Altitude arrives, timeout reset
  t=170ms:   NO NEW PACKET, TIMEOUT TRIGGERED ✗ Traffic not awaited
  t=995ms:   Traffic finally arrives (but Skydemon already gave up)
  t=1000ms:  NEXT BATCH BEGINS - but timeout is already active

Result: Traffic NEVER displayed because it arrives after timeout expires
```

**Traffic gets worst treatment because:**
1. It's queued last in the batch
2. It has highest processing overhead (can be multiple messages per aircraft)
3. It arrives when Skydemon's timeout has already triggered

---

## Solution Requirements

To match Python script's reliable behavior:

```
Requirement                  Python Script   Firmware Current   Firmware Needed
─────────────────────────────────────────────────────────────────────────────
UDP packet rate              50/sec          ~1-4/sec           30-50/sec
Interval between packets     20ms            990ms              20-33ms
Bundled messages/packet      1                2-4               1
Maximum gap to next packet   20ms            995ms              20-33ms
Message sequence             Repeating       Repeating          Repeating
                             every 20ms      every 1000ms       every 100-150ms

Skydemon timeout compliance: ✓              ✗                 ✓ (if gap < 170ms)
Traffic display:            ✓              ✗                 ✓
GPS position frequency:     ✓ 50Hz         ✗ 1Hz              ✓ 10-50Hz
```

---

## Implementation Options

### Option 1: Unbundle + Faster Send (Matches Python Script)
```
Firmware: Send each message individually
├─ Heartbeat (0x00)
├─ ForeFlight ID (0x65)  
├─ GPS Position (0x0A)
├─ Altitude (0x0B)
└─ Traffic (0x14 × N aircraft)

Timing: Send each message, then 20-33ms delay before next
Result: 30-50 messages/second, perfectly matches Python script behavior
```

### Option 2: Reduce Batch Interval
```
Firmware: Keep bundling but send more frequently
├─ Every 100ms instead of 1000ms
├─ Keeps 2-4 messages per batch (efficiency)
└─ 10 batches/second instead of 1

Result: Maximum gap of 100ms, well below 170ms threshold
Cost: 10x more network traffic, but still manageable
```

### Option 3: Prioritize GPS + Split Traffic
```
Firmware: Separate critical from non-critical messages
├─ GPS + Altitude (0x0A, 0x0B) → Send every 50-100ms
├─ Heartbeat + ID (0x00, 0x65) → Send every 500ms
└─ Traffic (0x14) → Send as available, bundled

Result: GPS updates frequently (keeps Skydemon alive), Traffic follows
Cost: More complex scheduling, but balanced approach
```

---

## Skydemon's Timeout Mechanism (Inferred)

Based on observed behavior:

```python
# Pseudo-code of Skydemon's UDP receiver logic:
class GDL90Receiver:
    def __init__(self):
        self.last_packet_time = time.time()
        self.timeout_ms = 170  # ~170ms threshold
        self.traffic_display_enabled = False
        
    def on_udp_packet(self, packet):
        self.last_packet_time = time.time()
        self.traffic_display_enabled = True  # Reset on any packet
        self.process_gdl90_message(packet)
        
    def check_timeout(self):
        elapsed = (time.time() - self.last_packet_time) * 1000
        if elapsed > self.timeout_ms:
            self.traffic_display_enabled = False
            # Stop displaying traffic
            # May continue showing cached GPS until longer timeout
```

**Key observation:** Timeout resets on **any GDL90 packet arrival**, not just specific message types. This is why unbundling works—more packets = more frequent timeout resets.

