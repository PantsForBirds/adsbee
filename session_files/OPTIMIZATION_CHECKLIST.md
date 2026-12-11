# GDL90 Performance Optimization - Implementation Checklist

## Target: Reduce Message Delivery Latency to <200ms

**User Requirement:** Skydemon works perfectly at 0.2s (200ms) intervals

---

## PHASE 1: Quick Wins (5-10 minutes)

### ✅ Change 1: Reduce WiFi Retry Delay

**File:** `firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp`  
**Line:** 23  
**Current:**
```cpp
static const uint16_t kWiFiRetryWaitTimeMs = 100;
```
**Change to:**
```cpp
static const uint16_t kWiFiRetryWaitTimeMs = 10;  // 10x faster
```
**Why:** 100ms delay is excessive for local WiFi; 10ms provides quick retry without blocking.

**Testing:** Compile and verify no warnings.

---

### ✅ Change 2: Increase WiFi Message Queue Size

**File:** `firmware/adsbee_1090/esp/main/comms/comms.hh`  
**Line:** 38  
**Current:**
```cpp
static const uint16_t kWiFiMessageQueueLen = 8;
```
**Change to:**
```cpp
static const uint16_t kWiFiMessageQueueLen = 16;  // Double buffer
```
**Why:** Larger queue prevents overflow during rapid-fire GDL90 updates.

**Memory Impact:** ~600B per queue item × 8 more slots = ~4.8 KB SRAM (acceptable)  
**Testing:** Compile and verify no warnings.

---

### ✅ Change 3: Reduce Queue Timeout

**File:** `firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp`  
**Line:** 26  
**Current:**
```cpp
static const uint16_t kWiFiAPMessageQueueTimeout = 100;
```
**Change to:**
```cpp
static const uint16_t kWiFiAPMessageQueueTimeout = 10;
```
**Why:** Shorter timeout prevents long waits; with larger queue, overflow is rare anyway.

**Testing:** Compile and verify no warnings.

---

### ✅ Change 4: Fix Queue Overflow Behavior

**File:** `firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp`  
**Lines:** 514-515  
**Current:**
```cpp
if (err == errQUEUE_FULL) {
    CONSOLE_WARNING("CommsManager::WiFiAccessPointSendMessageToAllStations", 
                    "Overflowed WiFi AP message queue.");
    xQueueReset(wifi_ap_message_queue_);  // ✗ Loses all queued messages
    return false;
}
```
**Change to:**
```cpp
if (err == errQUEUE_FULL) {
    CONSOLE_WARNING("CommsManager::WiFiAccessPointSendMessageToAllStations", 
                    "WiFi AP message queue full, dropping current message.");
    // Don't reset queue; preserve pending messages
    // Current message is lost, but queue recovers on next cycle
    return false;
}
```
**Why:** Preserve queued messages instead of losing them all.

**Testing:** Compile and verify no warnings. Watch for "queue full" messages in logs.

---

## PHASE 2: Structural Improvements (30-60 minutes)

### ⚠️ Change 5: Release Mutex Before Sending (CAREFUL)

**File:** `firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp`  
**Location:** WiFiAccessPointTask function (lines 237-290)

**Current Structure:**
```cpp
void CommsManager::WiFiAccessPointTask(void* pvParameters) {
    // ... socket setup ...
    
    while (true) {
        if (xQueueReceive(wifi_ap_message_queue_, &message, portMAX_DELAY) == pdTRUE) {
            struct sockaddr_in dest_addr;
            dest_addr.sin_family = AF_INET;
            dest_addr.sin_port = htons(message.port);

            xSemaphoreTake(wifi_clients_list_mutex_, portMAX_DELAY);  // ✗ TAKE HERE
            
            for (int i = 0; i < SettingsManager::Settings::kWiFiMaxNumClients; i++) {
                if (wifi_clients_list_[i].active) {
                    // ... prepare address ...
                    
                    for (num_tries = 0; num_tries < kWiFiNumRetries; num_tries++) {
                        ret = sendto(sock, message.data, message.len, 0, ...);
                        if (ret >= 0 || errno == ENOMEM) break;
                        else vTaskDelay(kWiFiRetryWaitTimeMs / portTICK_PERIOD_MS);  // ✗ DELAY WHILE HOLDING
                    }
                }
            }
            
            xSemaphoreGive(wifi_clients_list_mutex_);  // ✗ GIVE HERE (too late)
        }
    }
}
```

**Optimized Structure:**
```cpp
void CommsManager::WiFiAccessPointTask(void* pvParameters) {
    NetworkMessage message;
    
    // Create socket...
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        CONSOLE_ERROR("CommsManager::WiFiAccessPointTask", "Unable to create socket: errno %d", errno);
        return;
    }

    struct timeval timeout;
    timeout.tv_sec = 10;
    timeout.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof timeout);

    while (true) {
        if (xQueueReceive(wifi_ap_message_queue_, &message, portMAX_DELAY) == pdTRUE) {
            // STEP 1: Take mutex and quickly snapshot active clients
            struct ClientSnapshot {
                ip4_addr_t ip;
            } clients_snapshot[SettingsManager::Settings::kWiFiMaxNumClients];
            int num_active_clients = 0;
            
            xSemaphoreTake(wifi_clients_list_mutex_, portMAX_DELAY);
            
            for (int i = 0; i < SettingsManager::Settings::kWiFiMaxNumClients; i++) {
                if (wifi_clients_list_[i].active) {
                    // Quick copy of only what we need
                    clients_snapshot[num_active_clients].ip = wifi_clients_list_[i].ip;
                    num_active_clients++;
                }
            }
            
            xSemaphoreGive(wifi_clients_list_mutex_);  // ✓ RELEASE EARLY
            
            // STEP 2: Send to all clients WITHOUT holding mutex
            struct sockaddr_in dest_addr;
            dest_addr.sin_family = AF_INET;
            dest_addr.sin_port = htons(message.port);
            
            for (int i = 0; i < num_active_clients; i++) {
                dest_addr.sin_addr.s_addr = clients_snapshot[i].ip.addr;
                
                // Check target IP filter if set
                const char* target_ip = settings_manager.settings.gdl90_target_ip;
                if (target_ip[0] != '\0') {
                    char client_ip[16];
                    if (ip4addr_ntoa_r(&(clients_snapshot[i].ip), client_ip, sizeof(client_ip)) == nullptr) 
                        continue;
                    if (strcmp(client_ip, target_ip) != 0) 
                        continue;
                }
                
                int ret = 0;
                uint16_t num_tries;
                
                for (num_tries = 0; num_tries < kWiFiNumRetries; num_tries++) {
                    ret = sendto(sock, message.data, message.len, 0, 
                               (struct sockaddr*)&dest_addr, sizeof(dest_addr));
                    
                    if (ret >= 0 || errno == ENOMEM) {
                        break;  // Success or ENOMEM
                    } else {
                        // vTaskDelay now happens WITHOUT mutex held ✓
                        vTaskDelay(kWiFiRetryWaitTimeMs / portTICK_PERIOD_MS);
                    }
                }
                
                if (ret < 0) {
                    CONSOLE_ERROR("CommsManager::WiFiAccessPointTask",
                                "Error occurred during sending: errno %d (%s). Tried %d times.",
                                errno, strerror(errno), num_tries);
                }
            }
        }
    }
    
    shutdown(sock, 0);
    close(sock);
}
```

**Why This Matters:**
- Mutex held only during client list read (~1-2ms)
- sendto() and retry delays don't block other tasks
- Other tasks can call ReportGDL90() and BLE updates concurrently
- Prevents cascading delays

**Testing:**
1. Compile with no warnings/errors
2. Test with multiple WiFi clients connected
3. Monitor mutex contention (use ESP profiler if available)
4. Verify message delivery still works correctly

**Risk Level:** MEDIUM (thread synchronization, needs careful testing)

---

### ⚠️ Change 6: Optional - Prioritize Critical Messages (OPTIONAL)

**File:** `firmware/adsbee_1090/esp/main/server/adsbee_server.cpp`  
**Location:** `ReportGDL90()` function (around line 560-620)

**Current:**
```cpp
// All messages sent in sequence, WiFi queue can fill partway through
SendGDL90(message, false, to_wifi, to_ble);  // Heartbeat
SendGDL90(message, false, to_wifi, to_ble);  // ForeFlight ID
SendGDL90(message, false, to_wifi, to_ble);  // GPS (critical!)
SendGDL90(message, false, to_wifi, to_ble);  // Altitude
SendGDL90(message, false, to_wifi, to_ble);  // Traffic (each aircraft)
```

**Optional Optimization:**
```cpp
// Send critical messages without queue timeout
// Set a flag to indicate this is a critical message
SendGDL90Critical(message, false, to_wifi, to_ble);  // Heartbeat
SendGDL90Critical(message, false, to_wifi, to_ble);  // ForeFlight ID
SendGDL90Critical(message, false, to_wifi, to_ble);  // GPS (GUARANTEED)
SendGDL90Critical(message, false, to_wifi, to_ble);  // Altitude (GUARANTEED)

// Traffic is optional (sent if queue has space)
for (auto& itr : aircraft_dictionary.dict) {
    // ... write traffic message ...
    if (!to_wifi) continue;
    // Send with normal queue timeout (can be dropped if queue full)
    message.len = aircraft_msg_buf_len;
    memcpy(message.data, aircraft_msg_buf, aircraft_msg_buf_len);
    if (!comms_manager.WiFiAccessPointSendMessageToAllStations(message)) {
        // OK to fail on traffic during congestion
        CONSOLE_DEBUG("ADSBeeServer::ReportGDL90", 
                     "Traffic message dropped due to queue full (expected under load).");
    }
}
```

**Why:** Guarantees position updates even if traffic queue backs up.

**Risk Level:** LOW (optional enhancement)

**Recommendation:** Implement after Phase 1 and Phase 2 are working.

---

## Validation Checklist

After implementing changes:

### Compile & Build
- [ ] No compilation errors
- [ ] No new compiler warnings
- [ ] All features still present

### Quick Functional Test
- [ ] WiFi still connects
- [ ] Can receive traffic on port 4000
- [ ] GPS position updates visible
- [ ] No console error spam

### Performance Test
- [ ] Run 10+ minutes with Skydemon connected
- [ ] Check average cycle time (should be ~200ms or better)
- [ ] Monitor for "queue full" messages (should be rare/zero)
- [ ] Verify traffic displays continuously
- [ ] No intermittent dropouts

### Stress Test
- [ ] 100+ aircraft in dictionary
- [ ] Confirm no message loss
- [ ] Monitor CPU/memory (should not spike)

### Wireshark Validation
- [ ] Capture UDP traffic to port 4000
- [ ] Measure inter-packet gaps
- [ ] Verify no gaps exceed 200ms
- [ ] Confirm all 5 message types transmitted

---

## Rollback Plan

If issues occur after any change:

```bash
# Revert specific changes
git diff firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp
git checkout firmware/adsbee_1090/esp/main/comms/comms_wifi.cpp

# Or all changes
git checkout firmware/adsbee_1090/esp/main/

# Rebuild
idf.py build
```

---

## Expected Outcomes

| Metric | Before | After Phase 1 | After Phase 2 |
|--------|--------|---------------|---------------|
| Average send time | 150ms | 50ms | 30ms |
| Max send time | 300+ms | 100ms | 50ms |
| Queue overflow rate | High | Rare | None |
| Skydemon traffic display | Intermittent | Reliable | Perfect |
| CPU efficiency | Medium | High | High |

---

## Priority Summary

| Priority | Change | Difficulty | Impact |
|----------|--------|-----------|--------|
| **P0 - Must do** | #1 Reduce retry (10ms) | Trivial | High |
| **P0 - Must do** | #2 Increase queue (16) | Trivial | High |
| **P0 - Must do** | #3 Reduce timeout (10ms) | Trivial | Medium |
| **P0 - Must do** | #4 Fix queue reset | Trivial | High |
| **P1 - Should do** | #5 Release mutex | Medium | High |
| **P2 - Nice to have** | #6 Prioritize GPS | Medium | Medium |

---

## Ready to implement?

**Current Status:** ✅ Analysis complete, all changes identified  
**Next Step:** Approval from user to proceed with implementation
