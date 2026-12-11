# GDL90 "Frame" Definition Analysis

**Date:** Based on Python UDP broadcaster script provided  
**Critical Finding:** The 170ms timeout threshold mentioned by user was at **frame** granularity, NOT message granularity

---

## What is a "Frame" in the Python Script?

### Python Script Definition (broadcast_gdl90_loop function)

```python
def broadcast_gdl90_loop(
    frames: list[bytes],
    file_path: Path,
    port: int = 4000,
    broadcast_ip: str = "<broadcast>",
    interval: float = 0.02,              # KEY: Default 0.02 seconds (20ms) between frames
    eof_pause: float = 1.0,
) -> None:
    """Broadcast frames repeatedly; any key press stops and returns to the file menu."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        print(f"Frame interval: {interval}s | EOF pause: {eof_pause}s")
        
        with AnyKeyStopListener() as stop_listener:
            while True:
                cycle += 1
                for frame in frames:
                    if stop_listener.pressed():
                        print("\nBroadcast stopped by key press.")
                        return
                    sock.sendto(frame, (broadcast_ip, port))  # Send ONE frame per iteration
                    sent_total += 1
                    if interval > 0 and interruptible_sleep(interval, stop_listener):
                        print("\nBroadcast stopped by key press.")
                        return
```

### **A "Frame" = ONE complete 0x7E-delimited GDL90 packet sent as ONE UDP datagram**

**Key characteristics:**
1. Each frame is **extracted** from input file as complete 0x7E-delimited chunks
2. Each frame is **sent as a separate UDP datagram** via `sock.sendto(frame, (broadcast_ip, port))`
3. Frames are sent with **interval delay** between them (default 0.02s = 20ms, user-configurable)
4. Interval is applied to **each frame individually**, not to batches

---

## Frame Extraction Process

```python
def extract_gdl90_frames(data: bytes) -> list[bytes]:
    """Extract complete 0x7E-delimited frames, supporting shared/doubled flags."""
    frames: list[bytes] = []
    buf = bytearray()
    in_frame = False
    for byte in data:
        if byte == FLAG_BYTE:  # 0x7E
            if in_frame and len(buf) > 1:
                buf.append(flag)
                if len(buf) >= 4:
                    frames.append(bytes(buf))
            buf = bytearray([FLAG_BYTE])
            in_frame = True
        elif in_frame:
            buf.append(byte)
    return frames
```

**Result:** Each extracted `frame` is a **complete message** from `0x7E` to `0x7E` (flag-delimited)

---

## Critical Timing Insight

### Python Script Default Timing
- **Default frame interval:** 0.02 seconds = **20ms between UDP packets**
- **At EOF:** 1.0 second pause before restarting loop
- **User-configurable:** Can set any interval at runtime

### User's 170ms (0.17s) Finding
When user set `interval = 0.17`, Skydemon stopped showing traffic.

**What this means:**
- Skydemon timeout is roughly **150-170ms** without receiving a GDL90 packet
- **Below 170ms:** Works fine  
- **At 170ms+:** Starts timing out

---

## Firmware vs. Python Script Comparison

### Python Script (Works with Skydemon)
```
Time 0ms:   Send frame 1 (e.g., 0x00 Heartbeat) + sleep 20ms
Time 20ms:  Send frame 2 (e.g., 0x65 ForeFlight ID) + sleep 20ms
Time 40ms:  Send frame 3 (e.g., 0x0A GPS Position) + sleep 20ms
Time 60ms:  Send frame 4 (e.g., 0x0B Altitude) + sleep 20ms
Time 80ms:  Send frame 5 (e.g., 0x14 Traffic) + sleep 20ms
Time 100ms: Send frame 1 (next cycle) + sleep 20ms
...
Maximum gap: 20ms ✓ Well below 170ms timeout
```

### Firmware (Intermittent, fails Skydemon)
```
Time 0ms:    Queue all 5 message types (0x00, 0x65, 0x0A, 0x0B, 0x14)
Time ~995ms: Next batch queued
Time ~1990ms: Next batch queued
...
Maximum gap: 1000ms ✗ 6x EXCEEDS 170ms timeout
```

**Additional problem in firmware:**
- Bundling: Multiple messages packed into 2-4 UDP packets per batch
- Timing variance: Traffic (0x14) arrives at ~995ms, not spread evenly at 20ms intervals

---

## Why Python Script Works

1. **Unbundled:** Each GDL90 message in its own UDP datagram
2. **Frequent:** 20ms intervals = 50 packets/second (can go lower)
3. **Consistent:** Every frame sent at **exactly** the specified interval
4. **Skydemon-compatible:** Frame rate of ~50Hz is within Skydemon's timeout window

---

## Why Firmware Fails

1. **Bundled:** 2-4 messages per UDP packet every 1000ms
2. **Infrequent:** 1000ms intervals = 1 batch/second (100x slower)
3. **Inconsistent:** Traffic messages arrive at end of batch cycle (990-995ms)
4. **Skydemon-incompatible:** 1000ms > 170ms timeout = no traffic display

---

## Solution Path

**Option A: Send each message separately (like Python script)**
- Remove bundling in `ReportGDL90()` function
- Send each message type independently to WiFi queue
- Results in ~5-10 messages/second spread over ~1000ms cycle

**Option B: Increase WiFi frame send rate**
- Reduce `gdl90_wifi_interval_ms` from 1000ms to 100-150ms
- Keep bundling but send batches more frequently
- Results in Skydemon receiving updates every 100-150ms

**Option C: Unbundle + increase frequency**
- Separate messages in `ReportGDL90()`
- Send at higher rate (~20-50ms intervals, like Python script)
- Results in smooth, frequent updates like Python script

---

## Technical Notes

### GDL90 Protocol Details
- **Frame delimiter:** 0x7E (flag byte, start and end)
- **Escape byte:** 0x7D (for escaping 0x7E/0x7D inside payload)
- **CRC:** CRC-CCITT over payload (flags and escape not included)
- **Message types** in firmware cycle:
  - 0x00: Heartbeat (8 bytes)
  - 0x65: ForeFlight ID (variable)
  - 0x0A: Ownship Altitude/GPS (variable)
  - 0x0B: Ownship Geometric Altitude (variable)
  - 0x14: Traffic Report (25-27 bytes per aircraft)

### Skydemon Behavior
- **Timeout:** ~150-170ms without receiving any GDL90 packet
- **Display refresh:** Needs frequent position/traffic updates
- **GPS priority:** Position (0x0A/0x0B) is most critical
- **Traffic priority:** Secondary, but must arrive frequently

---

## Conclusion

**The Python script sends one complete GDL90 message per UDP datagram, with configurable delays between datagrams (default 20ms). This creates a continuous stream of frequent updates (~50/second) that keeps Skydemon from timing out.**

**The firmware batches all 5 message types and sends them together every 1000ms, creating a gap of up to 1000ms between UDP packets. Skydemon expects updates within ~170ms, so it times out and stops displaying traffic.**

**Key insight:** "Frame" in the Python script = individual GDL90 message packet, not a batch of messages. The 20ms frame interval = 20ms between each packet sent over UDP.
