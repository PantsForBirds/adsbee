#include "ublox_max_m10.hh"

#include "comms.hh"             // For comms_manager (UART I/O) and CONSOLE_* logging.
#include "hal.hh"               // For get_time_since_boot_ms().
#include "hardware/watchdog.h"  // For watchdog_update() during the blocking init/config pass.

void UbloxMAXM10::SendUbxFrame(uint8_t msg_class, uint8_t msg_id, const uint8_t* payload,
                               uint16_t payload_len) {
    WriteUbxFrame(msg_class, msg_id, payload, payload_len, [](uint8_t byte) {
        comms_manager.iface_putc(SettingsManager::kGNSSUART, static_cast<char>(byte));
    });
}

bool UbloxMAXM10::ScanForUbxMessage(uint8_t want_class, uint8_t want_id, uint32_t timeout_ms, uint8_t* out_payload,
                                    uint16_t out_cap, uint16_t* out_len, bool* is_ack) {
    UbxFramer frame;
    const uint32_t start_ms = get_time_since_boot_ms();
    while (get_time_since_boot_ms() - start_ms < timeout_ms) {
        char c;
        if (!ReadBufferedByte(c)) continue;
        const auto event = frame.IngestByte(static_cast<uint8_t>(c), get_time_since_boot_ms());
        if (frame.cls() != want_class || (want_id != kUbxIdWildcard && frame.id() != want_id)) continue;
        if (event == UbxFramer::Event::payload && out_payload && frame.payload_index() < out_cap) {
            out_payload[frame.payload_index()] = static_cast<uint8_t>(c);
        } else if (event == UbxFramer::Event::complete) {
            if (is_ack) *is_ack = frame.id() == kUbxIdAckAck;
            if (out_len) *out_len = frame.length();
            return true;
        }
    }
    return false;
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
    pps_clock_.set_max_label_delay_us(link_baudrate_ >= kFastLinkMinBaudrate ? kFastLinkMaxLabelDelayUs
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
    if (!value_size_bytes || value_size_bytes > sizeof(value_out)) return false;
    uint8_t req[4 + 4];
    AppendCfgKeyValue(req, BeginCfgValget(req, kCfgGetLayerRam), key_id, 0, 0);
    SendUbxFrame(kUbxClassCfg, kUbxIdCfgValget, req, sizeof(req));

    // Response (UBX-CFG-VALGET, version 1): version(0x01) + layer + position(u2) + repeated
    // [key(u4) + value]. For our single-key request the first (only) pair starts at offset 4.
    uint8_t resp[4 + 4 + 8];  // header + one key + up to an 8-byte value.
    uint16_t resp_len = 0;
    if (!ScanForUbxMessage(kUbxClassCfg, kUbxIdCfgValget, kAckTimeoutMs, resp, sizeof(resp), &resp_len,
                           nullptr)) {
        return false;  // No VALGET response (key unknown to the receiver, or timed out).
    }
    return ReadCfgValue(resp, resp_len, kCfgGetLayerRam, key_id, value_size_bytes, value_out);
}

bool UbloxMAXM10::CfgValSet(uint32_t key_id, uint64_t value, uint8_t value_size_bytes, uint8_t layers) {
    // Payload: version(0) + layers + reserved[2] + cfgData(key + value).
    if (!value_size_bytes || value_size_bytes > sizeof(value)) return false;
    uint8_t payload[4 + 4 + 8];
    uint16_t len = AppendCfgKeyValue(payload, BeginCfgValset(payload, layers), key_id, value, value_size_bytes);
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

    // TEMPORARY diagnostic: enable periodic UBX-MON-RF (antenna/AGC/noise) and UBX-NAV-SAT
    // (per-satellite C/N0 + count) output so DebugDumpModuleStatus can report why no fix is acquired.
    // Remove with the rest of the GNSS debug instrumentation.
    CfgValSetU1(kCfgMsgoutUbxMonRfUart1, 1, layers);
    CfgValSetU1(kCfgMsgoutUbxNavSatUart1, 1, layers);

    return true;
}

void UbloxMAXM10::ResendRuntimeConfig() {
    // After a UART handover (ESP32 flash) the module kept running; just re-assert the NMEA output
    // selection to RAM so sentences resume. Cheap and non-destructive -- no full config pass, so
    // the live fix is undisturbed.
    ApplyRuntimeMessageConfig(kCfgLayerRam);
    // TEMPORARY: also restore the diagnostic UBX output (remove with the rest of the debug hooks).
    CfgValSetU1(kCfgMsgoutUbxMonRfUart1, 1, kCfgLayerRam);
    CfgValSetU1(kCfgMsgoutUbxNavSatUart1, 1, kCfgLayerRam);
}

void UbloxMAXM10::DebugIngestByte(char c) {
    const uint8_t byte = static_cast<uint8_t>(c);
    const auto event = sniff_frame_.IngestByte(byte, get_time_since_boot_ms());
    if (event == UbxFramer::Event::complete) {
        DebugDecodeSniffedFrame();
        return;
    }
    if (event != UbxFramer::Event::payload) return;

    const uint16_t index = sniff_frame_.payload_index();
    if (index < sizeof(sniff_buf_)) sniff_buf_[index] = byte;
    if (sniff_frame_.cls() == kUbxClassNav && sniff_frame_.id() == kUbxIdNavSat) {
        if (index == 0) sniff_nav_sat_max_cno_ = 0;
        if (index >= 10 && (index - 10) % 12 == 0 && byte > sniff_nav_sat_max_cno_) sniff_nav_sat_max_cno_ = byte;
    }
}

void UbloxMAXM10::DebugDecodeSniffedFrame() {
    // TEMPORARY: store a snapshot from the just-completed sniffed frame.
    if (sniff_frame_.cls() == kUbxClassMon && sniff_frame_.id() == kUbxIdMonRf && sniff_frame_.length() >= 4 + 24) {
        // Block 0 starts at payload offset 4; fields relative to block base: +1 flags(jam bits1..0),
        // +2 antStatus, +3 antPower, +12 noisePerMS(u2), +14 agcCnt(u2), +18 magI, +20 magQ.
        const uint8_t* blk = &sniff_buf_[4];
        mon_rf_jamming_ = blk[1] & 0x03;
        mon_rf_ant_status_ = blk[2];
        mon_rf_ant_power_ = blk[3];
        mon_rf_noise_ = static_cast<uint16_t>(blk[12] | (blk[13] << 8));
        mon_rf_agc_ = static_cast<uint16_t>(blk[14] | (blk[15] << 8));
        mon_rf_mag_i_ = blk[18];
        mon_rf_mag_q_ = blk[20];
        mon_rf_valid_ = true;
    } else if (sniff_frame_.cls() == kUbxClassNav && sniff_frame_.id() == kUbxIdNavSat && sniff_frame_.length() >= 8) {
        nav_sat_numsvs_ = sniff_buf_[5];
        nav_sat_max_cno_ = sniff_nav_sat_max_cno_;
        nav_sat_valid_ = true;
    }
}

void UbloxMAXM10::DebugDumpModuleStatus() {
    // TEMPORARY: print the latest sniffed MON-RF + NAV-SAT snapshot (remove with the rest of the
    // GNSS debug instrumentation).
    if (mon_rf_valid_) {
        static const char* kAntStatusStr[] = {"INIT", "DONTKNOW", "OK", "SHORT", "OPEN"};
        static const char* kAntPowerStr[] = {"OFF", "ON", "DONTKNOW"};
        const char* ant_status_s = mon_rf_ant_status_ < 5 ? kAntStatusStr[mon_rf_ant_status_] : "?";
        const char* ant_power_s = mon_rf_ant_power_ < 3 ? kAntPowerStr[mon_rf_ant_power_] : "?";
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS RF: jam=%u antStatus=%u(%s) antPower=%u(%s) noise=%u agc=%u(/8191) magI=%u magQ=%u\r\n",
                       mon_rf_jamming_, mon_rf_ant_status_, ant_status_s, mon_rf_ant_power_, ant_power_s, mon_rf_noise_,
                       mon_rf_agc_, mon_rf_mag_i_, mon_rf_mag_q_);
    } else {
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS RF: waiting for UBX-MON-RF frame...\r\n");
    }
    if (nav_sat_valid_) {
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS SAT: numSvs=%u maxCno=%u dBHz\r\n", nav_sat_numsvs_, nav_sat_max_cno_);
    } else {
        CONSOLE_INFO("UbloxMAXM10::DebugDumpModuleStatus", "GNSS SAT: waiting for UBX-NAV-SAT frame...\r\n");
    }
}
