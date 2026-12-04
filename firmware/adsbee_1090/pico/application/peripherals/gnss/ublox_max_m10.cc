#include "ublox_max_m10.hh"

#include "comms.hh"             // For comms_manager (UART I/O) and CONSOLE_* logging.
#include "hal.hh"               // For get_time_since_boot_ms().
#include "hardware/watchdog.h"  // For watchdog_update() during the blocking init/config pass.

namespace {

// Append a UBX-CFG-VALSET cfgData entry (4-byte key, little-endian, followed by value_size value
// bytes, little-endian) to buf at offset. Returns the new offset.
uint16_t AppendCfgKeyValue(uint8_t* buf, uint16_t offset, uint32_t key_id, uint64_t value,
                           uint8_t value_size_bytes) {
    buf[offset++] = key_id & 0xFF;
    buf[offset++] = (key_id >> 8) & 0xFF;
    buf[offset++] = (key_id >> 16) & 0xFF;
    buf[offset++] = (key_id >> 24) & 0xFF;
    for (uint8_t i = 0; i < value_size_bytes; i++) {
        buf[offset++] = (value >> (8 * i)) & 0xFF;
    }
    return offset;
}

// 8-bit Fletcher checksum computed over a UBX frame's class, id, length, and payload bytes.
struct UbxChecksum {
    uint8_t a = 0;
    uint8_t b = 0;
    void Update(uint8_t byte) {
        a = static_cast<uint8_t>(a + byte);
        b = static_cast<uint8_t>(b + a);
    }
};

// Sanity cap on received UBX payload lengths. The largest replies we expect (UBX-NAV-SAT, UBX-MON-VER) are a few
// hundred bytes; anything bigger is a corrupted length field, and swallowing it would desync the scanner from the
// stream until timeout.
constexpr uint16_t kUbxMaxRxPayloadLenBytes = 1024;

}  // namespace

void UbloxMAXM10::SendUbxFrame(uint8_t msg_class, uint8_t msg_id, const uint8_t* payload,
                               uint16_t payload_len) {
    comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(kUbxSync1));
    comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(kUbxSync2));

    UbxChecksum checksum;

    uint8_t header[4] = {msg_class, msg_id, static_cast<uint8_t>(payload_len & 0xFF),
                         static_cast<uint8_t>((payload_len >> 8) & 0xFF)};
    for (uint8_t i = 0; i < sizeof(header); i++) {
        comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(header[i]));
        checksum.Update(header[i]);
    }
    for (uint16_t i = 0; i < payload_len; i++) {
        comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(payload[i]));
        checksum.Update(payload[i]);
    }
    comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(checksum.a));
    comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(checksum.b));
}

bool UbloxMAXM10::ScanForUbxMessage(uint8_t want_class, uint8_t want_id, uint32_t timeout_ms, uint8_t* out_payload,
                                    uint16_t out_cap, uint16_t* out_len, bool* is_ack) {
    // Minimal UBX frame state machine that scans the incoming byte stream (which also carries NMEA)
    // for a complete, well-formed UBX frame whose class/id match want_class/want_id. Up to out_cap
    // payload bytes are copied into out_payload (if provided); out_len receives the full payload
    // length. For ACK/NAK frames, is_ack (if provided) distinguishes ACK-ACK from ACK-NAK.
    enum State : uint8_t { kSync1, kSync2, kClass, kId, kLen1, kLen2, kPayload, kCkA, kCkB } state = kSync1;
    uint8_t msg_class = 0, msg_id = 0;
    uint16_t payload_len = 0, payload_idx = 0;
    UbxChecksum checksum;
    uint8_t received_ck_a = 0;

    uint32_t start_ms = get_time_since_boot_ms();
    char c;
    while (get_time_since_boot_ms() - start_ms < timeout_ms) {
        if (!ReadBufferedByte(c)) {
            continue;  // No byte available yet; keep polling until timeout.
        }
        uint8_t b = static_cast<uint8_t>(c);
        switch (state) {
            case kSync1:
                if (b == kUbxSync1) state = kSync2;
                break;
            case kSync2:
                checksum = UbxChecksum();
                state = (b == kUbxSync2) ? kClass : kSync1;
                break;
            case kClass:
                msg_class = b;
                checksum.Update(b);
                state = kId;
                break;
            case kId:
                msg_id = b;
                checksum.Update(b);
                state = kLen1;
                break;
            case kLen1:
                payload_len = b;
                checksum.Update(b);
                state = kLen2;
                break;
            case kLen2:
                payload_len |= static_cast<uint16_t>(b) << 8;
                checksum.Update(b);
                payload_idx = 0;
                if (payload_len > kUbxMaxRxPayloadLenBytes) {
                    state = kSync1;  // Implausible length (corrupted frame); resync instead of swallowing the stream.
                } else {
                    state = (payload_len == 0) ? kCkA : kPayload;
                }
                break;
            case kPayload:
                if (out_payload != nullptr && payload_idx < out_cap) out_payload[payload_idx] = b;
                checksum.Update(b);
                if (++payload_idx >= payload_len) state = kCkA;
                break;
            case kCkA:
                received_ck_a = b;
                state = kCkB;
                break;
            case kCkB:
                // Frame complete. Only accept it if the Fletcher checksum verifies, so corrupted frames (or
                // coincidental byte sequences in the interleaved NMEA stream) can't be mistaken for real replies/ACKs.
                // want_id == kUbxIdWildcard matches any id within want_class.
                if (received_ck_a == checksum.a && b == checksum.b && msg_class == want_class &&
                    (want_id == kUbxIdWildcard || msg_id == want_id)) {
                    if (is_ack != nullptr) *is_ack = (msg_id == kUbxIdAckAck);
                    if (out_len != nullptr) *out_len = payload_len;
                    return true;
                }
                state = kSync1;  // Bad checksum or not the frame we're after; keep scanning.
                break;
        }
    }
    return false;  // Timed out.
}

bool UbloxMAXM10::WaitForUbxMessage(uint8_t want_class, uint8_t want_id, uint32_t timeout_ms, bool* is_ack) {
    return ScanForUbxMessage(want_class, want_id, timeout_ms, nullptr, 0, nullptr, is_ack);
}

bool UbloxMAXM10::WaitForAck(uint8_t acked_class, uint8_t acked_id) {
    // The module replies to a VALSET with UBX-ACK-ACK (class 0x05 id 0x01) on success or
    // UBX-ACK-NAK (id 0x00) on failure. Match any frame in the ACK class so a NAK is detected
    // immediately (rather than scanning until timeout), and distinguish ACK from NAK via is_ack.
    // (acked_class/acked_id are not separately verified against the payload because in our init flow
    // only one VALSET is outstanding at a time.)
    (void)acked_class;
    (void)acked_id;
    bool is_ack = false;
    if (!WaitForUbxMessage(kUbxClassAck, kUbxIdWildcard, kAckTimeoutMs, &is_ack)) {
        return false;  // No ACK/NAK before timeout.
    }
    return is_ack;
}

bool UbloxMAXM10::Init() {
    // Expect the module where we last commanded it; ProbeLiveness() falls back to the other candidates.
    link_baudrate_ = BaudRateSetting();
    UpdateLabelDelay();
    return GNSSReceiver::Init();
}

void UbloxMAXM10::ApplyBaudRateSetting() {
    if (suspended_) return;  // uart0 belongs to the ESP32 flasher; ClaimUart() programs it on resume.
    uint32_t target = BaudRateSetting();
    if (target == link_baudrate_) {
        uart_set_baudrate(config_.uart_handle, link_baudrate_);
        return;
    }
    if (active_ && healthy_ && !initializing_) {
        // The module answers at the link rate: command it to the new one.
        if (!SwitchModuleBaudrate(target)) healthy_ = false;  // Lost it; the unhealthy retry probes every candidate.
        return;
    }
    // Not talking to the module (disabled, or not yet found): only our side moves, and the next probe tries the old
    // rate too.
    link_baudrate_ = target;
    uart_set_baudrate(config_.uart_handle, link_baudrate_);
    UpdateLabelDelay();
}

void UbloxMAXM10::SetLinkBaudrate(uint32_t baudrate) {
    SetUartBaudrate(baudrate);
    link_baudrate_ = baudrate;
    UpdateLabelDelay();
}

void UbloxMAXM10::UpdateLabelDelay() {
    pps_clock_.set_max_label_delay_us(GnssDiag::NominalBaud(link_baudrate_) >= kFastLinkMinBaudrate
                                          ? kFastLinkMaxLabelDelayUs
                                          : PPSClock::kMaxLabelDelayUs);
}

uint16_t UbloxMAXM10::ProbeBaudrates(uint32_t (&rates)[kMaxProbeBaudrates]) const {
    const uint32_t candidates[kMaxProbeBaudrates] = {link_baudrate_, BaudRateSetting(), kPowerUpBaudrate,
                                                     kInterfaceDescriptionDefaultBaudrate};
    uint16_t n = 0;
    for (uint32_t candidate : candidates) {
        bool seen = candidate == 0;
        for (uint16_t i = 0; i < n; i++) seen |= rates[i] == candidate;
        if (!seen) rates[n++] = candidate;
    }
    return n;
}

bool UbloxMAXM10::PollMonVer(uint32_t attempts) {
    for (uint32_t attempt = 0; attempt < attempts; attempt++) {
        SendUbxFrame(kUbxClassMon, kUbxIdMonVer, nullptr, 0);
        if (WaitForUbxMessage(kUbxClassMon, kUbxIdMonVer, kProbeTimeoutMs)) {
            return true;
        }
        watchdog_update();
    }
    return false;
}

bool UbloxMAXM10::ProbeLiveness() {
    // Poll UBX-MON-VER (a zero-length payload is a poll request per interface description S3.5.2)
    // and wait briefly for the reply (class/id 0x0A 0x04). UBX in/out are enabled on UART1 in the
    // module's factory-default state, so a present module answers even before our config pass runs.
    //
    // Retry over kProbeRounds rounds rather than probing once: u-blox does not publish a fixed
    // Vcc-to-UART-ready time and recommends polling MON-VER until it answers, so a module still
    // finishing its cold-start on the first poll is caught on a later attempt instead of being
    // declared absent. Each round tries every baud rate the module may be at: the one we commanded
    // (warm start: RAM/BBR kept it) first, then the power-up defaults (cold module, BBR lost). Poke the
    // watchdog between attempts since this whole path runs before the main super-loop's first poke.
    uint32_t rates[kMaxProbeBaudrates];
    uint16_t num_rates = ProbeBaudrates(rates);
    for (uint32_t round = 0; round < kProbeRounds; round++) {
        for (uint16_t i = 0; i < num_rates; i++) {
            if (rates[i] != link_baudrate_) SetLinkBaudrate(rates[i]);
            if (PollMonVer(1)) {
                return true;
            }
        }
    }
    // Keep listening for NMEA at the most likely rate.
    if (rates[0] != link_baudrate_) SetLinkBaudrate(rates[0]);
    return false;
}

bool UbloxMAXM10::SwitchModuleBaudrate(uint32_t target) {
    uint32_t old_baudrate = link_baudrate_;
    if (target == old_baudrate) return true;
    // The ACK may come at either rate, or be cut off by the switch (u-blox doesn't say), so its result means nothing:
    // waiting for it (up to kAckTimeoutMs) just lets the command finish. MON-VER at the new rate is the check.
    (void)CfgValSetU4(kCfgUart1Baudrate, target, kCfgLayerRam | kCfgLayerBbr);
    sleep_ms(kBaudSwitchSettleMs);
    SetLinkBaudrate(target);
    if (PollMonVer(kProbeRounds)) {
        CONSOLE_INFO("UbloxMAXM10::SwitchModuleBaudrate", "GNSS UART %lu -> %lu baud.",
                     static_cast<unsigned long>(old_baudrate), static_cast<unsigned long>(target));
        return true;
    }
    SetLinkBaudrate(old_baudrate);
    if (PollMonVer(kProbeRounds)) {
        CONSOLE_WARNING("UbloxMAXM10::SwitchModuleBaudrate",
                        "GNSS module did not answer at %lu baud; staying at %lu.", static_cast<unsigned long>(target),
                        static_cast<unsigned long>(old_baudrate));
        return true;
    }
    CONSOLE_WARNING("UbloxMAXM10::SwitchModuleBaudrate", "GNSS module lost switching from %lu to %lu baud.",
                    static_cast<unsigned long>(old_baudrate), static_cast<unsigned long>(target));
    return false;
}

bool UbloxMAXM10::CfgValGet(uint32_t key_id, uint8_t value_size_bytes, uint64_t& value_out) {
    // Poll one key from the RAM layer. Request payload: version(0) + layer(0=RAM) + position(u2=0)
    // + key(u4). (See interface description S3.10.4.)
    uint8_t req[4 + 4];
    req[0] = 0x00;  // version 0 (poll request)
    req[1] = 0x00;  // layer 0 = RAM (the effective, running config)
    req[2] = 0x00;  // position lo
    req[3] = 0x00;  // position hi
    AppendCfgKeyValue(req, 4, key_id, 0, 0);  // key only, no value bytes for a poll request.
    SendUbxFrame(kUbxClassCfg, kUbxIdCfgValget, req, sizeof(req));

    // Response (UBX-CFG-VALGET, version 1): version(0x01) + layer + position(u2) + repeated
    // [key(u4) + value]. For our single-key request the first (only) pair starts at offset 4.
    uint8_t resp[4 + 4 + 8];  // header + one key + up to an 8-byte value.
    uint16_t resp_len = 0;
    if (!ScanForUbxMessage(kUbxClassCfg, kUbxIdCfgValget, kAckTimeoutMs, resp, sizeof(resp), &resp_len,
                           nullptr)) {
        return false;  // No VALGET response (key unknown to the receiver, or timed out).
    }
    // Need the 4-byte header + 4-byte key + value_size_bytes of value.
    if (resp_len < static_cast<uint16_t>(4 + 4 + value_size_bytes)) {
        return false;  // Response too short (e.g. key not present in this layer).
    }
    uint64_t value = 0;
    for (uint8_t i = 0; i < value_size_bytes; i++) {
        value |= static_cast<uint64_t>(resp[4 + 4 + i]) << (8 * i);
    }
    value_out = value;
    return true;
}

bool UbloxMAXM10::CfgValSet(uint32_t key_id, uint64_t value, uint8_t value_size_bytes, uint8_t layers) {
    // Payload: version(0) + layers + reserved[2] + cfgData(key + value).
    uint8_t payload[4 + 4 + 8];
    payload[0] = 0x00;    // version 0 (transactionless)
    payload[1] = layers;  // RAM/BBR/Flash bitfield
    payload[2] = 0x00;    // reserved
    payload[3] = 0x00;    // reserved
    uint16_t len = AppendCfgKeyValue(payload, 4, key_id, value, value_size_bytes);

    SendUbxFrame(kUbxClassCfg, kUbxIdCfgValset, payload, len);
    return WaitForAck(kUbxClassCfg, kUbxIdCfgValset);
}

bool UbloxMAXM10::CfgValSetU1Many(const DiagOutput* items, uint16_t num_items, uint8_t layers) {
    // Payload: version(0) + layers + reserved[2] + num_items x (key + U1 value).
    uint8_t payload[4 + kNumDiagOutputs * 5];
    if (num_items > kNumDiagOutputs) return false;
    payload[0] = 0x00;
    payload[1] = layers;
    payload[2] = 0x00;
    payload[3] = 0x00;
    uint16_t len = 4;
    for (uint16_t i = 0; i < num_items; i++) len = AppendCfgKeyValue(payload, len, items[i].key_id, items[i].rate, 1);
    SendUbxFrame(kUbxClassCfg, kUbxIdCfgValset, payload, len);
    return WaitForAck(kUbxClassCfg, kUbxIdCfgValset);
}

int32_t UbloxMAXM10::SyncConfigDefaults(uint32_t deadline_ms) {
    // Read-modify-write the firmware default configuration table into RAM + BBR. For each key, read
    // the current value with VALGET and only VALSET it when it differs. On an already-provisioned
    // module every key already matches, so nothing is written: the live navigation solution and the
    // BBR-held ephemeris/almanac/last-position survive and the module hot-starts. BBR persists
    // because V_BCKP is on an always-on rail. (Warm/hot-start-sensitive keys are commented out of
    // kUbloxConfigDefaults so they're never touched here -- see ublox_max_m10_defaults.hh.)
    //
    // Each key costs up to kAckTimeoutMs if unanswered, so a module that dies partway through this
    // ~371-key pass could otherwise stall past the watchdog window. Poke the watchdog each iteration
    // and abort (returning negative) once deadline_ms passes so the caller can mark the receiver
    // unhealthy and fall back, rather than the watchdog rebooting us mid-init.
    uint8_t layers = kCfgLayerRam | kCfgLayerBbr;
    int32_t num_written = 0;
    uint16_t num_read_fail = 0;
    for (uint32_t i = 0; i < kNumUbloxConfigDefaults; i++) {
        watchdog_update();
        // Signed difference is overflow-safe for wrapping millisecond timestamps.
        if (static_cast<int32_t>(get_time_since_boot_ms() - deadline_ms) >= 0) {
            CONSOLE_WARNING("UbloxMAXM10::SyncConfigDefaults",
                            "Config pass exceeded %lu ms budget after %lu/%u keys (%u read-backs failed so far); "
                            "module unresponsive, aborting.",
                            static_cast<unsigned long>(kInitConfigBudgetMs), static_cast<unsigned long>(i),
                            static_cast<unsigned>(kNumUbloxConfigDefaults), num_read_fail);
            return -1;
        }
        const UbloxCfgDefault& d = kUbloxConfigDefaults[i];
        uint64_t current = 0;
        if (!CfgValGet(d.key_id, d.size_bytes, current)) {
            // Couldn't read this key back; write it to be safe (fresh module / unknown state).
            num_read_fail++;
            if (CfgValSet(d.key_id, d.value, d.size_bytes, layers)) num_written++;
            continue;
        }
        if (current != d.value) {
            if (CfgValSet(d.key_id, d.value, d.size_bytes, layers)) num_written++;
        }
    }
    CONSOLE_INFO("UbloxMAXM10::SyncConfigDefaults",
                 "Config sync: wrote %ld/%u keys (%u read-backs failed).", static_cast<long>(num_written),
                 static_cast<unsigned>(kNumUbloxConfigDefaults), num_read_fail);
    return num_written;
}

void UbloxMAXM10::ApplyRuntimeMessageConfig(uint8_t layers) {
    // Factory default for NMEA message output rates is 0 (off); we need GGA + RMC at 1 Hz, plus GST for the
    // altitude error estimate (GDL90 ownship geometric altitude VFOM).
    CfgValSetU1(kCfgMsgoutNmeaGgaUart1, 1, layers);
    CfgValSetU1(kCfgMsgoutNmeaRmcUart1, 1, layers);
    CfgValSetU1(kCfgMsgoutNmeaGstUart1, 1, layers);
    // Silence the other NMEA sentences we don't consume, to reduce UART traffic.
    CfgValSetU1(kCfgMsgoutNmeaGsaUart1, 0, layers);
    CfgValSetU1(kCfgMsgoutNmeaGsvUart1, 0, layers);
    CfgValSetU1(kCfgMsgoutNmeaGllUart1, 0, layers);
    CfgValSetU1(kCfgMsgoutNmeaVtgUart1, 0, layers);
}

bool UbloxMAXM10::SendInitCommands() {
    // Quick liveness probe first: if the module is absent/unresponsive, bail immediately so we
    // don't grind through the full config pass and stall boot. Init() marks the receiver unhealthy
    // on a false return so the app falls back gracefully.
    if (!ProbeLiveness()) {
        return false;
    }
    // The config pass below turns the full diagnostics output off (CFG-MSGOUT defaults); UpdateVendor() turns it back
    // on if the ESP32 still asks for it. The module's identity (MON-VER, SEC-UNIQID) is kept.
    diag_parser_.Clear(false);
    diag_output_on_ = false;
    diag_last_attempt_ms_ = 0;

    // Move the link to the GNSS baud setting before the config pass: ~370 VALGET
    // round trips of ~33 B on the wire (16 B poll + 17-24 B reply) are ~13 s at 9600, more than
    // kInitConfigBudgetMs, and ~1.1 s at 115200 (plus the module's reply time). CFG-UART1-BAUDRATE is excluded
    // from kUbloxConfigDefaults (see WARM-START PRESERVE note there) so the sync doesn't fight it. On a
    // warm start the module already answered at the setting and nothing is sent: even a
    // same-value VALSET on this key can make the module briefly reset/re-latch its UART.
    if (link_baudrate_ != BaudRateSetting() && !SwitchModuleBaudrate(BaudRateSetting())) {
        return false;
    }

    // Read-modify-write the default table: writes only the keys that differ, so a module we've
    // already provisioned keeps its warm/hot-start data untouched. Bounded by kInitConfigBudgetMs so
    // a module that answers the probe but then stops responding can't stall init past the watchdog
    // window; a negative return means the budget was blown -> bail unhealthy and let the app fall back.
    uint32_t config_deadline_ms = get_time_since_boot_ms() + kInitConfigBudgetMs;
    if (SyncConfigDefaults(config_deadline_ms) < 0) {
        return false;
    }

    // Application-specific config on top of the defaults (RAM + BBR). These are idempotent writes;
    // if the module already has them, VALSET is harmless. (Kept as unconditional writes rather than
    // read-modify-write since they're few and none is warm-start-sensitive.)
    uint8_t layers = kCfgLayerRam | kCfgLayerBbr;

    // NMEA sentence selection.
    ApplyRuntimeMessageConfig(layers);

    // Enable AssistNow Autonomous so the module predicts its own orbits and shortens time-to-fix
    // even after a genuine cold start (factory default is disabled).
    CfgValSetL(kCfgAnaUseAna, true, layers);

    // Periodic UBX-MON-RF (antenna/AGC/noise) and UBX-NAV-SAT (per-satellite C/N0 + count) output for GnssDiag and
    // DebugDumpModuleStatus (why no fix is acquired).
    CfgValSetU1(kCfgMsgoutUbxMonRfUart1, 1, layers);
    CfgValSetU1(kCfgMsgoutUbxNavSatUart1, 1, layers);

    return true;
}

void UbloxMAXM10::ResendRuntimeConfig() {
    // After a UART handover (ESP32 flash) the module kept running; just re-assert the NMEA output
    // selection to RAM so sentences resume. Cheap and non-destructive -- no full config pass, so
    // the live fix is undisturbed.
    ApplyRuntimeMessageConfig(kCfgLayerRam);
    // Also restore the UBX status output, and the full diagnostics output on the next UpdateVendor() if asked for.
    CfgValSetU1(kCfgMsgoutUbxMonRfUart1, 1, kCfgLayerRam);
    CfgValSetU1(kCfgMsgoutUbxNavSatUart1, 1, kCfgLayerRam);
    diag_output_on_ = false;
    diag_last_attempt_ms_ = 0;
}

void UbloxMAXM10::GetDiag(GnssDiag& out) {
    diag_requested_ = true;
    uint32_t now_ms = get_time_since_boot_ms();
    diag_parser_.Snapshot(out, now_ms);
    out.module_present = healthy_ ? 1 : 0;
    out.link_baudrate = link_baudrate_;
    out.full_output = diag_output_on_ ? 1 : 0;
}

bool UbloxMAXM10::ClearAssistData() {
    if (!active_ || suspended_ || initializing_) return false;
    uint8_t frame[UbxDiagParser::kCfgRstFrameLen];
    UbxDiagParser::BuildCfgRst(UbxDiagParser::kNavBbrAssistData, UbxDiagParser::kResetModeGnssOnly, frame);
    for (uint8_t b : frame) comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(b));
    // CFG-RST is not acknowledged (M10 SPG 5.10 3.10.2). A GNSS-only reset leaves the processor, UART and RAM
    // configuration running; MON-VER shows the module is still there.
    comms_manager.FlushUARTTx(SettingsManager::kGNSSUART, kUartTxFlushTimeoutMs);
    sleep_ms(kBaudSwitchSettleMs);
    const bool answered = PollMonVer(kProbeRounds);
    // Drop the old solution from the block (identity kept), restore the RAM output config, and send the diagnostics
    // VALSET again on the next UpdateVendor() (RAM only: belt and braces, the GNSS-only reset keeps the RAM layer).
    diag_parser_.Clear(false);
    if (answered) ResendRuntimeConfig();
    diag_output_on_ = false;
    diag_last_attempt_ms_ = 0;
    CONSOLE_INFO("UbloxMAXM10::ClearAssistData", "GNSS assistance data cleared (navBbrMask 0x%04x); module %s.",
                 UbxDiagParser::kNavBbrAssistData, answered ? "answered" : "did not answer");
    return answered;
}

void UbloxMAXM10::UpdateVendor(uint32_t now_ms) {
    // Nominal rate (FullOutputFits): a GNSS baud setting stored before #222 is the hardware-rounded 38399 for 38400
    // (Winglet board 1); a plain `< 38400` kept the output off there without a word.
    if (!diag_requested_ || diag_output_on_ || !healthy_) return;
    if (!GnssDiag::FullOutputFits(link_baudrate_)) {
        if (!diag_baud_warned_) {
            diag_baud_warned_ = true;
            CONSOLE_WARNING("UbloxMAXM10::UpdateVendor",
                            "GNSS diagnostics need the GNSS UART at %lu baud or faster (now %lu): MON-RF + NAV-SAT only.",
                            static_cast<unsigned long>(kDiagMinBaudrate), static_cast<unsigned long>(link_baudrate_));
        }
        return;
    }
    if (diag_last_attempt_ms_ != 0 && now_ms - diag_last_attempt_ms_ < kDiagRetryIntervalMs) return;
    diag_last_attempt_ms_ = now_ms;
    // One VALSET into RAM only: the outputs end with a reboot, and the config pass (RAM + BBR defaults) turns them off.
    // The ACK wait drops the NMEA received meanwhile (one epoch at most), like every VALSET after init.
    diag_output_on_ = CfgValSetU1Many(kDiagOutputs, kNumDiagOutputs, kCfgLayerRam);
    if (!diag_output_on_) {
        CONSOLE_WARNING("UbloxMAXM10::UpdateVendor", "GNSS module refused the diagnostics output; retrying in %lu ms.",
                        static_cast<unsigned long>(kDiagRetryIntervalMs));
        return;
    }
    // Module identity, polled once: the replies are parsed from the stream like the periodic output.
    SendUbxFrame(kUbxClassMon, kUbxIdMonVer, nullptr, 0);
    SendUbxFrame(kUbxClassSec, kUbxIdSecUniqId, nullptr, 0);
}

void UbloxMAXM10::DebugIngestByte(char c) {
    // UBX frames interleaved with the NMEA: the diagnostics output and polled replies (UbxDiagParser).
    diag_parser_.Ingest(static_cast<uint8_t>(c), get_time_since_boot_ms());
}

void UbloxMAXM10::DebugDumpModuleStatus() {
    // TEMPORARY: print the latest MON-RF + NAV-SAT (remove with the rest of the GNSS debug instrumentation).
    const GnssDiag& d = diag_parser_.diag();
    if (d.Has(GnssDiag::kMsgMonRf)) {
        static const char* kAntStatusStr[] = {"INIT", "DONTKNOW", "OK", "SHORT", "OPEN"};
        static const char* kAntPowerStr[] = {"OFF", "ON", "DONTKNOW"};
        const GnssDiag::MonRf& rf = d.rf;
        const char* ant_status_s = rf.ant_status < 5 ? kAntStatusStr[rf.ant_status] : "?";
        const char* ant_power_s = rf.ant_power < 3 ? kAntPowerStr[rf.ant_power] : "?";
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS RF: jam=%u antStatus=%u(%s) antPower=%u(%s) noise=%u agc=%u(/8191) magI=%u magQ=%u\r\n",
                       rf.jamming_state, rf.ant_status, ant_status_s, rf.ant_power, ant_power_s, rf.noise_per_ms,
                       rf.agc_cnt, rf.mag_i, rf.mag_q);
    } else {
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS RF: waiting for UBX-MON-RF frame...\r\n");
    }
    if (d.Has(GnssDiag::kMsgNavSat)) {
        uint8_t max_cno = 0;
        for (uint8_t i = 0; i < d.num_sats; i++) max_cno = d.sats[i].cno > max_cno ? d.sats[i].cno : max_cno;
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS SAT: numSvs=%u maxCno=%u dBHz\r\n", d.num_svs, max_cno);
    } else {
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS SAT: waiting for UBX-NAV-SAT frame...\r\n");
    }
}
