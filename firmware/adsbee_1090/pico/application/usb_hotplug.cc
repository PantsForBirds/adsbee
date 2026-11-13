#include "usb_hotplug.hh"

#include <cstdint>

#include "hardware/structs/usb.h"  // usb_hw->sof_rd: last SOF frame number seen from the host.
#include "pico/time.h"              // For repeating_timer_t / add_repeating_timer_ms.

// TinyUSB device functions. We forward-declare them with C linkage rather than including "tusb.h":
// pico_stdio_usb keeps its TinyUSB device-stack config private to its own compilation, so including
// tusb.h here leaves the tud_* API undeclared (CFG_TUD_ENABLED is not visible to us). These symbols
// are compiled into pico_stdio_usb / TinyUSB and resolve at link time. Signatures verified against
// TinyUSB device/usbd.h. (tud_ready() is a header-only inline, so we use tud_mounted() directly.)
extern "C" {
bool tud_mounted(void);     // Device is enumerated and configured.
bool tud_connected(void);   // A host has sent a SETUP since the last bus reset (enumeration under way).
bool tud_suspended(void);   // Bus idle (host gone, or suspended) after a connection.
bool tud_disconnect(void);  // Disable the D+ pull-up.
bool tud_connect(void);     // Enable the D+ pull-up (re-present the device to the host).
}

namespace {

// Spacing between the disconnect and connect halves of a re-present, and the base timer period.
// ~250 ms is the value confirmed on the RPi forums to satisfy Windows 11 (macOS is more lenient).
constexpr int32_t kUsbReconnectTimerMs = 250;

// Two-phase state so no single timer callback has to block for the full spacing: one fire drops the
// pull-up, the next fire re-asserts it.
enum class UsbReconnectPhase : uint8_t { kIdle, kDisconnected };
UsbReconnectPhase usb_phase = UsbReconnectPhase::kIdle;
repeating_timer_t usb_reconnect_timer;

// Only re-present after the bus has been quiet (no SOFs, no control traffic) for this many fires, and give the
// host this many fires after each re-attach. Dropping the pull-up while a host is mid-enumeration (it is not "mounted"
// until SET_CONFIGURATION) aborts it: Linux then logs "device not accepting address, error -71" and, if each
// attempt takes longer than one timer period, the device never enumerates. Seen on Winglet Rev B behind a hub.
constexpr int32_t kQuietFiresBeforeReconnect = 8;  // 2 s
constexpr int32_t kGraceFiresAfterReconnect = 8;   // 2 s
int32_t quiet_fires = 0;
uint32_t last_sof = 0;

// True when the host sent a SOF since the last call. A host sends one every 1 ms from the end of bus reset,
// so this also covers the reset and SET_ADDRESS phases, before the first SETUP marks us connected.
bool SofSinceLastCall() {
    const uint32_t sof = usb_hw->sof_rd & USB_SOF_RD_BITS;
    const bool changed = sof != last_sof;
    last_sof = sof;
    return changed;
}

// Fires every kUsbReconnectTimerMs on the default alarm pool (core0). Never cancelled: it keeps
// running forever and checks the USB state each fire, which is how it self-heals across
// unplug/replug (there is no VBUS event to re-arm on) and stays inert on bus-powered devices.
bool UsbReconnectTimerCb(repeating_timer_t*) {
    if (usb_phase == UsbReconnectPhase::kIdle) {
        const bool sof = SofSinceLastCall();
        if (tud_mounted() || sof || (tud_connected() && !tud_suspended())) {
            // Enumerated, or a host is driving the bus (reset, addressing, configuring): leave it alone.
            quiet_fires = 0;
            return true;
        }
    }
    switch (usb_phase) {
        case UsbReconnectPhase::kIdle:
            if (++quiet_fires < kQuietFiresBeforeReconnect) {
                break;
            }
            // Drop the pull-up this fire...
            tud_disconnect();
            usb_phase = UsbReconnectPhase::kDisconnected;
            quiet_fires = 0;
            break;
        case UsbReconnectPhase::kDisconnected:
            // ...re-assert it next fire, manufacturing a fresh attach edge for a late host.
            tud_connect();
            usb_phase = UsbReconnectPhase::kIdle;
            quiet_fires = -kGraceFiresAfterReconnect;
            break;
    }
    return true;  // Keep the timer running.
}

}  // namespace

void UsbHotplugInit() {
    add_repeating_timer_ms(kUsbReconnectTimerMs, UsbReconnectTimerCb, nullptr, &usb_reconnect_timer);
}
