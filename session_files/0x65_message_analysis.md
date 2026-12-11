# GDL90 0x65 ForeFlight Message Analysis - SkyDemon Intermittency

## The Issue: Message Ordering

**Current adsbee_PA GDL90 WiFi packet structure** (from `ReportGDL90()` function):

```
Packet contents in order:
1. [Heartbeat]  (0x00)
2. [ForeFlight ID]  (0x65, sub-ID 0x00)  ← THIS MIGHT BE THE PROBLEM
3. [Ownship Report]  (0x0A)
4. [Ownship Geometric Altitude]  (0x0B, optional)
5. [Traffic Report 1]  (0x14)
6. [Traffic Report 2]  (0x14)
7. ... more traffic reports bundled as many as fit in max packet size
```

## Code Evidence

**From `adsbee_server.cpp` lines 535-690:**

```cpp
bool ADSBeeServer::ReportGDL90(bool to_wifi, bool to_ble) {
    CommsManager::NetworkMessage message;
    message.port = kGDL90Port;

    // ... ownship data prep ...

    // Heartbeat Message
    message.len = gdl90.WriteGDL90HeartbeatMessage(...);
    SendGDL90(message, false, to_wifi, to_ble);  // Send 0x00
    message.len = 0;

    // ForeFlight ID: names the device and declares the datum of the Ownship Geometric Altitude message (WGS-84).
    message.len = gdl90.WriteGDL90ForeFlightIDMessage(message.data, ...);
    SendGDL90(message, false, to_wifi, to_ble);  // Send 0x65
    message.len = 0;

    // Ownship Report
    message.len = gdl90.WriteGDL90TargetReportMessage(message.data, ...);
    SendGDL90(message, false, to_wifi, to_ble);  // Send 0x0A
    message.len = 0;

    // Ownship Geometric Altitude
    if (GDL90Reporter::BuildOwnshipGeometricAltitudeData(...)) {
        message.len = gdl90.WriteGDL90OwnshipGeometricAltitudeMessage(...);
        SendGDL90(message, false, to_wifi, to_ble);  // Send 0x0B
        message.len = 0;
    }

    // Traffic Reports - bundled into one or more packets
    for (auto& aircraft : aircraft_dictionary.dict) {
        const uint16_t aircraft_msg_buf_len = write_traffic(...);
        if (aircraft_msg_buf_len == 0) continue;
        
        if (message.len + aircraft_msg_buf_len <= kMaxLenBytes) {
            // Append to existing message (BUNDLING)
            memcpy(message.data + message.len, aircraft_msg_buf, aircraft_msg_buf_len);
            message.len += aircraft_msg_buf_len;
        } else {
            // Send current packet, start new one
            comms_manager.WiFiAccessPointSendMessageToAllStations(message);
            memcpy(message.data, aircraft_msg_buf, aircraft_msg_buf_len);
            message.len = aircraft_msg_buf_len;
        }
    }
    
    // Send remaining data
    if (to_wifi && message.len > 0) {
        comms_manager.WiFiAccessPointSendMessageToAllStations(message);
    }

    return true;
}
```

## Hypothesis: 0x65 Message is Breaking SkyDemon's Parser

### Why This Could Be the Problem:

1. **Standard GDL90 devices usually DON'T send 0x65 early in the stream**
   - Bolder Flight Systems Hub: Sends heartbeat first, then system messages, then ownship, then traffic
   - Stratux: Focus on heartbeat and traffic, not custom extensions
   - SkyEcho2: Unknown, but likely minimal custom extensions

2. **SkyDemon might not handle 0x65 properly when it arrives early**
   - If SkyDemon's parser expects: Heartbeat → Ownship → Traffic
   - But gets: Heartbeat → **0x65** → Ownship → Traffic
   - It might skip or misparse everything after the 0x65

3. **Parser state machine issue**
   - The 0x65 message contains device metadata, NOT traffic data
   - SkyDemon might enter a "waiting for traffic" state after heartbeat
   - When it gets 0x65 (metadata), it might discard it or enter an error state
   - This could cause intermittent display (buffer corruption, state reset, etc.)

4. **Timing/Packet Boundary Issue**
   - The 0x65 message is sent as a **separate UDP packet** from traffic
   - If SkyDemon's parser expects all setup messages in one stream, it might:
     - Buffer the 0x65 alone
     - Wait for more data
     - Timeout or reset the connection
     - Or discard the 0x65 and lose sync

## The Working Solution (ESP32 Test Script)

Your ESP32 test script sends **only one traffic message per UDP packet**:
- No bundling
- No 0x65 messages (or minimal metadata)
- Simple: Heartbeat + Traffic, that's it
- **SkyDemon shows traffic reliably**

**This suggests:**
- The 0x65 ForeFlight ID message is either:
  - Causing parser state issues
  - Or the bundling of multiple messages per packet is the actual problem

## Comparison: What We SHOULD Compare

### Three Test Cases:

**Case 1 (Current adsbee_PA):**
```
Per packet:  [0x00] [0x65] [0x0A] [0x0B] [0x14] [0x14] [0x14]...
Result:      Intermittent traffic display
```

**Case 2 (Remove 0x65):**
```
Per packet:  [0x00] [0x0A] [0x0B] [0x14] [0x14] [0x14]...
Result:      ??? (likely fixed, but need to test)
```

**Case 3 (Unbundle like ESP32):**
```
Per packet:  [0x14]  only
Result:      Works reliably (you already know this)
```

## Recommendation

**Before completing the bundling configuration feature**, test a quick hypothesis:

**Comment out the 0x65 message** in `ReportGDL90()` and see if SkyDemon traffic display improves:

```cpp
// ForeFlight ID: names the device and declares the datum of the Ownship Geometric Altitude message (WGS-84).
// message.len = gdl90.WriteGDL90ForeFlightIDMessage(message.data, ...);
// SendGDL90(message, false, to_wifi, to_ble);
// message.len = 0;
```

**Expected outcomes:**
- If traffic display becomes reliable → **0x65 is the problem** (or early positioning of it)
- If traffic display is still intermittent → **bundling or something else is the problem**

This is a 2-line change to test, and would be much faster than:
- Packet capture and Wireshark analysis
- Settings migration implementation
- Building/flashing
- Testing with both modes

## Files Involved

- **Main issue location:** `firmware/adsbee_1090/esp/main/server/adsbee_server.cpp` lines 573-576
  - Sending the 0x65 ForeFlight ID message
  
- **Message implementation:** `firmware/common/comms/gdl90/gdl90_utils.hh`
  - Defines `kGDL90MessageIDForeFlight = 0x65`
  
- **Sending logic:** `firmware/adsbee_1090/esp/main/server/adsbee_server.cpp:573-576`
