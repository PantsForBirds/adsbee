#include "sub_ghz_radio.hh"

#include <posix/unistd.h>  // For usleep.

#include "adsbee.hh"
#include "hal.hh"
#include "macros.hh"
#include "sub_ghz_packet_decoder.hh"
#include "unit_conversions.hh"  // for CeilBitsToBytes

extern "C" {
#include DeviceFamily_constructPath(driverlib/rf_prop_mailbox.h)  // For status codes.
}

static const uint32_t kRxRestartTimeoutMs = 5000;
static const UATRxStart::ChipTiming& kRxStartTiming = UATRxStart::kCC1314;
// Max wait for CMD_TX_TEST (TRIG_NOW) to leave the PENDING state after being posted.
static const uint32_t kCWTestStartTimeoutMs = 100;

static const uint16_t kNumPartialDataEntries = SubGHzRadio::kRxPacketQueueLen;
static const uint16_t kPartialDataEntryHeaderSizeBytes = 12;
static const uint16_t kPartialDataEntryNumAppendedBytes = 6;  // Appended Bytes determined by the settings below.
// Headroom beyond the largest packet (a 552-byte UAT uplink). Without it the entry is an EXACT fit:
// the stored bytes (len word + header + payload + appended) equal the entry's usable capacity, so
// "packet ended" and "element reached the end of the entry" (TRM 26.3.2.7.4) land on the same byte,
// and the radio CPU resolves that collision by ending CMD_PROP_RX_ADV with PROP_ERROR_PAR (0x3800,
// "observed illegal parameter") on every uplink. The packet still delivers (RX_OK fires first), but
// each uplink logged a spurious error and inflated the restart counter.
static const uint16_t kPartialDataEntryPayloadHeadroomBytes = 16;
static const uint16_t kPartialDataEntryPayloadSizeBytes =
    SubGHzRadio::kRxPacketMaxLenBytes + kPartialDataEntryPayloadHeadroomBytes;
static const uint16_t kPartialDataEntryPayloadLenSzBytes = 2;  // Length field size in bytes.

static const uint16_t kPacketHeaderSizeBytes = 1;  // Equivalent to CeilBitsToBytes(RF_cmdPropRxAdv.hdrConf.numHdrBits);

// Entry stride, rounded up to word alignment: TI's queue layout requires every data entry to start
// word aligned (RFQueue.h pads each entry the same way); rfc_dataEntryPartial_t is aligned(4).
static const uint16_t kPartialDataEntryUnpaddedSizeBytes =
    sizeof(rfc_dataEntryPartial_t) + kPartialDataEntryPayloadLenSzBytes + kPacketHeaderSizeBytes +
    kPartialDataEntryPayloadSizeBytes + kPartialDataEntryNumAppendedBytes;
static const uint16_t kPartialDataEntrySizeBytes = (kPartialDataEntryUnpaddedSizeBytes + 3) & ~uint16_t{3};
static_assert(kPartialDataEntrySizeBytes % 4 == 0, "Partial data entry stride must be word aligned.");

static const RF_EventMask kRxEventMask =
    RF_EventMdmSoft | RF_EventNDataWritten | (RF_EventRxEntryDone | RF_EventRxOk | RF_EventRxNOk) |
    (RF_EventLastCmdDone | RF_EventCmdCancelled | RF_EventCmdAborted | RF_EventCmdStopped);

static volatile int16_t current_packet_len_bytes = INT16_MIN;

// Receive format of the current mode, set by Init(). Read by the RF callback and HandlePacketRx().
enum RxFormat : uint8_t { kRxFormatUAT = 0, kRxFormatADSL };
static volatile RxFormat rx_format = kRxFormatUAT;
static volatile uint8_t adsl_channel = RawADSLPacket::kChannelUnknown;
// ADS-L frequencies: 868 MHz + fractFreq / 65536 MHz.
static const uint16_t kADSLFreqMHz = 868;
static const uint16_t kADSLFractFreq868_2MHz = 0x3333;
static const uint16_t kADSLFractFreq868_4MHz = 0x6666;
static const uint16_t kUATFreqMHz = 978;
// SET_LEN for a reception whose length byte is invalid: shorter than what has arrived, so the RF core ends it now.
static const uint16_t kADSLRejectRxLenBytes = 1;

// Packet RX Configuration
//  ------------------------------------------------------------------------------------------------------------------------
//  | Partial Data Entry Header | Payload Length (lenSz Bytes) | Payload Bytes | Optional Appended Bytes
//  ------------------------------------------------------------------------------------------------------------------------

// Optional appended bytes
//  -------------------------------------------------------
//  | CRC1 | CRC0 | RSSI | TS0 | TS1 | TS2 | TS3 | Status |
//  -------------------------------------------------------
static uint8_t rx_data_entry_buf[kNumPartialDataEntries * kPartialDataEntrySizeBytes] __attribute__((aligned(4)));
static rfc_dataEntryPartial_t* partial_data_entry_ptrs[kNumPartialDataEntries] = {0};

// This is the entry that we are currently allowed to read from (not being used by the RF core).
static rfc_dataEntryPartial_t* current_read_entry;

static dataQueue_t rx_data_queue;

// Technical Reference Manual Section 23.7.5.4: https://www.ti.com/lit/ug/swcu117i/swcu117i.pdf
void rf_cmd_callback(RF_Handle h, RF_CmdHandle ch, RF_EventMask e) {
    // CONSOLE_INFO("SubGHzRadio", "RF command completed with handle %p, command handle %d, event mask %u", h, ch, e);

    if (e & RF_EventMdmSoft) {
        // Preamble detected. Get ready to figure out packet length!
        current_packet_len_bytes = INT16_MIN;
    }

    // Set the packet length once per packet, from the receive format's length field (irqIntv=0 fires at 16 bytes, so
    // the first payload bytes are ready).
    if ((e & RF_EventNDataWritten) && current_packet_len_bytes < 0) {
        const uint8_t* rx_data = &(current_read_entry->rxData) + kPartialDataEntryPayloadLenSzBytes;
        switch (rx_format) {
            case kRxFormatADSL: {
                // ADS-L: the header byte is the first chip byte. The first two chip bytes carry the Manchester coded
                // length byte. rxLen counts the bytes after the header.
                uint16_t num_chip_bytes = RawADSLPacket::ChipBytesFromLengthChips(rx_data[0], rx_data[1]);
                current_packet_len_bytes =
                    num_chip_bytes > 0 ? num_chip_bytes - kPacketHeaderSizeBytes : kADSLRejectRxLenBytes;
                break;
            }
            case kRxFormatUAT:
            default: {
                // UAT: the last 4 bits of the sync word (first 4 bits of the payload) and the MDB type code.
                uint8_t sync_word_ls4 = rx_data[0] & 0x0F;
                uint8_t mdb_type_code = rx_data[1] >> 3;
                current_packet_len_bytes =
                    SubGHzPacketDecoder::UATSyncWordLSBAndMDBTypeCodeToMessageLenBytes(sync_word_ls4, mdb_type_code);
                break;
            }
        }
        rfc_CMD_PROP_SET_LEN_t RF_cmdPropSetLen = {.commandNo = CMD_PROP_SET_LEN,
                                                   .rxLen = (uint16_t)(current_packet_len_bytes)};
        // A failed SET_LEN (e.g. CMDSTA ContextError from arriving after the RX command ended)
        // would otherwise be invisible; count it (no console in ISR context).
        if (RF_runImmediateCmd(h, (uint32_t*)&RF_cmdPropSetLen) != RF_StatCmdDoneSuccess) {
            subg_radio.set_len_error_count = subg_radio.set_len_error_count + 1;
        }
    }

    // The receive command ends after every packet. Uplinks in neighboring slots are 1.2 ms apart, so start the next
    // command here, on the other data entry, before copying the packet out of this one.
    static rfc_dataEntryPartial_t* received_entry = nullptr;
    if (e & RF_EventRxOk) {
        received_entry = current_read_entry;
    }
    if (e & (RF_EventLastCmdDone | RF_EventCmdCancelled | RF_EventCmdAborted | RF_EventCmdStopped)) {
        if (rx_format == kRxFormatADSL) {
            // The ADS-L PHY raises no RF_EventMdmSoft at sync, so arm the length lookup for the next packet here.
            current_packet_len_bytes = INT16_MIN;
        }
        rfc_dataEntryPartial_t* ended_entry = current_read_entry;
        current_read_entry = (rfc_dataEntryPartial_t*)(ended_entry->pNextEntry);
        rx_data_queue.pCurrEntry = (uint8_t*)current_read_entry;
        subg_radio.HandleRxCommandEnd();
        // rx_enabled is false while a debug RSSI scan owns the RX command; drop anything that
        // happens to match a UAT sync word off-frequency instead of feeding it to the decoder.
        if (received_entry == ended_entry && subg_radio.rx_enabled) {
            subg_radio.HandlePacketRx(ended_entry);
        }
        received_entry = nullptr;
        ended_entry->status = DATA_ENTRY_PENDING;
    }
}

bool SubGHzRadio::Init() {
    RF_Params rf_params;
    RF_Params_init(&rf_params);

    // Overriding settings from smartrf/smartrf_settings.c.
    /* RF_cmdPropRxAdv  - Advanced Rx command settings. */
    RF_cmdPropRxAdv.pQueue = &rx_data_queue;
    RF_cmdPropRxAdv.pOutput = (uint8_t*)&rx_statistics_;
    RF_cmdPropRxAdv.rxConf = {
        .bAutoFlushIgnored = 0,  // If 1, automatically discard ignored packets from RX queue.
        .bAutoFlushCrcErr = 0,   // If 1, automatically discard packets with CRC error from RX queue.
        // bIncludeHdr must be 1 to receive the first byte after sync in the data entry. For UAT this is the last byte
        // of the full 36 bit sync word.
        .bIncludeHdr =
            1,  // If 1, include the received header or length byte in the stored packet; otherwise discard it.
        .bIncludeCrc = 0,       // 2 bytes (if default CRC is used)
        .bAppendRssi = 1,       // 1 byte
        .bAppendTimestamp = 1,  // 4 bytes
        .bAppendStatus = 1      // 1 Byte
    };
    // The command ends after every packet (bRepeatOk = bRepeatNok = 0). In repeat mode the RF core appends the next
    // packet to the partial data entry of the previous one.

    // Must be 0 (unlimited) so that CMD_PROP_SET_LEN (called in RF_EventNDataWritten) can shorten reception for
    // ADSB packets instead of always receiving the full 552-byte uplink length. If the RF callback is preempted
    // before CMD_PROP_SET_LEN fires, the RF core keeps writing until the data entry is full (kRxPacketMaxLenBytes),
    // at which point PROP_ERROR_RXFULL fires — not a memory stomp. RF software interrupt priority must be higher
    // than SPI priority; 1 point higher works well, higher values cause instability.
    RF_cmdPropRxAdv.maxPktLen = 0;

    // No address field.
    RF_cmdPropRxAdv.addrConf = {0};

    // Radio setup commands: both use a 32-bit sync word (UAT: the last 4 bits of its 36-bit sync word discriminate the
    // format; ADS-L: the Manchester coded sync word).
    RF_cmdPropRadioDivSetup.formatConf.nSwBits = 32;
    RF_cmdPropRadioDivSetupADSL.formatConf.nSwBits = 32;

    // Set up the data queue.
    for (uint16_t i = 0; i < kNumPartialDataEntries; i++) {
        // Fill out the addresses first so that our pNextEntry assignment works in the next loop.
        partial_data_entry_ptrs[i] = (rfc_dataEntryPartial_t*)&rx_data_entry_buf[i * kPartialDataEntrySizeBytes];
    }

    for (uint16_t i = 0; i < kNumPartialDataEntries; i++) {
        rfc_dataEntryPartial_t* entry = partial_data_entry_ptrs[i];
        entry->length = sizeof(rfc_dataEntryPartial_t::pktStatus) + sizeof(rfc_dataEntryPartial_t::nextIndex) +
                        kPacketHeaderSizeBytes + kPartialDataEntryPayloadLenSzBytes +
                        kPartialDataEntryPayloadSizeBytes + kPartialDataEntryNumAppendedBytes;
        entry->config.irqIntv = 0;  // Set interrupt interval. We only need 1 byte after the header, increase to reduce
                                    // interrupt frequency. 0=16
        entry->config.type = DATA_ENTRY_TYPE_PARTIAL;
        entry->config.lenSz = kPartialDataEntryPayloadLenSzBytes;
        entry->status = DATA_ENTRY_PENDING;
        entry->pNextEntry = (uint8_t*)partial_data_entry_ptrs[(i + 1) % kNumPartialDataEntries];  // Circular queue.

        // Sentinel values for debuging.
        memset(&(entry->rxData) + kPartialDataEntryPayloadLenSzBytes, 0xAA + i,
               kPartialDataEntryPayloadSizeBytes + kPartialDataEntryNumAppendedBytes);
    }
    rx_data_queue.pCurrEntry = (uint8_t*)partial_data_entry_ptrs[0];
    rx_data_queue.pLastEntry = nullptr;

    current_read_entry = (rfc_dataEntryPartial_t*)(rx_data_queue.pCurrEntry);

    // Protocol configuration: each receive mode sets its own sync words, header, radio setup command and frequency.
    RF_RadioSetup* radio_setup;
    switch (mode_) {
        case SettingsManager::kSubGHzRadioModeADSLRx868_2MHz:
        case SettingsManager::kSubGHzRadioModeADSLRx868_4MHz: {
            // ADS-L (M-band, 868.2 or 868.4 MHz). Syncs on the Manchester coded sync word; the radio stores raw chips
            // and software decodes them.
            const bool channel_868_4 = mode_ == SettingsManager::kSubGHzRadioModeADSLRx868_4MHz;
            RF_cmdPropRxAdv.syncWord0 = RawADSLPacket::kSyncWordChips;
            RF_cmdPropRxAdv.syncWord1 = 0;  // No alternative sync word.
            // The first chip byte is stored as the header byte, so the data entry layout matches UAT.
            RF_cmdPropRxAdv.hdrConf = {.numHdrBits = 8, .lenPos = 0, .numLenBits = 0};
            RF_cmdFs.frequency = kADSLFreqMHz;
            RF_cmdFs.fractFreq = channel_868_4 ? kADSLFractFreq868_4MHz : kADSLFractFreq868_2MHz;
            adsl_channel = channel_868_4 ? RawADSLPacket::kChannel868_4MHz : RawADSLPacket::kChannel868_2MHz;
            radio_setup = (RF_RadioSetup*)&RF_cmdPropRadioDivSetupADSL;
            rx_format = kRxFormatADSL;
            break;
        }
        case SettingsManager::kSubGHzRadioModeUATRx:
        case SettingsManager::kSubGHzRadioModeUATRxNoUplink:
        default:
            // UAT (978 MHz), also the default mode.
            // Sync on the most significant 32 bits of the 36 bit sync word. Save the last 4 bits of sync for
            // discrimination between uplink and ADSB packets in the payload. syncWord1 is "alternative sync word if
            // non-zero" (rf_prop_cmd.h), so 0 disables uplink reception at the RF core entirely
            // (AT+SUBG_MODE=UAT_RX_NO_UPLINK): no 552-byte receptions and no FEC decode work for uplinks.
            RF_cmdPropRxAdv.syncWord0 = RawSubGHzPacket::kUATSyncWordMS32;
            RF_cmdPropRxAdv.syncWord1 = UplinkRxEnabled() ? RawUATUplinkPacket::kSyncWordMS32 : 0;
            // The last 4 bits of the sync word are the header byte, so the rest of the packet stays byte-aligned.
            RF_cmdPropRxAdv.hdrConf = {.numHdrBits = 4, .lenPos = 0, .numLenBits = 0};
            RF_cmdFs.frequency = kUATFreqMHz;
            RF_cmdFs.fractFreq = 0;
            radio_setup = (RF_RadioSetup*)&RF_cmdPropRadioDivSetup;
            rx_format = kRxFormatUAT;
            break;
    }

    rf_handle_ = RF_open(&rf_object_, &RF_prop, radio_setup, &rf_params);
    if (!rf_handle_) {
        CONSOLE_ERROR("SubGHzRadio::Init", "Failed to open RF device.");
        return false;  // Failed to open RF handle.
    }
    rf_open_count++;

    RF_EventMask ret = RF_runCmd(rf_handle_, (RF_Op*)&RF_cmdFs, RF_PriorityNormal, nullptr, 0);
    if (ret != RF_EventLastCmdDone) {
        CONSOLE_ERROR("SubGHzRadio::Init", "Failed to set frequency.");
        RF_close(rf_handle_);
        rf_handle_ = nullptr;
        return false;  // Failed to run command FS.
    }

    return StartPacketRx();
}

bool SubGHzRadio::DeInit() {
    if (rf_handle_ != nullptr) {
        RF_close(rf_handle_);
        rf_handle_ = nullptr;
    }
    return true;
}

bool SubGHzRadio::Suspend() {
    if (rf_handle_ == nullptr) {
        return true;  // Already closed (e.g. user-disabled via AT+RX_ENABLE): nothing holds the RF core.
    }
    // Release the RF core so the MCU can reach STANDBY: the RF core holds a
    // PowerCC26XX_DISALLOW_STANDBY constraint the entire time it is powered. Abort the continuous RX
    // command (abrupt mode 0 -- it has no graceful stopping boundary), then DeInit()'s RF_close pends
    // on the queue and powers the RF core down, releasing the constraint. Mirrors the CW-test restore.
    rx_enabled = false;
    RF_cancelCmd(rf_handle_, rx_cmd_handle_, 0);
    return DeInit();
}

bool SubGHzRadio::Resume() {
    // Re-open the RF core and restart UAT reception after a Suspend()/STANDBY cycle (unless the user has
    // the receiver disabled). Init() re-runs the full RF_open + CMD_FS + StartPacketRx sequence, the same
    // known-good path StopCWTest() uses.
    return RestoreRx();
}

bool SubGHzRadio::RestoreRx() {
    if (!rx_requested_) {
        rx_enabled = false;
        return true;  // User has the receiver disabled: leave the RF client closed.
    }
    rx_enabled = true;
    return Init();
}

bool SubGHzRadio::SetRxEnabled(bool enabled) {
    rx_requested_ = enabled;
    if (!enabled) {
        if (rf_handle_ == nullptr || !rx_enabled) {
            // Already closed, or a CW/RSSI test / Suspend() owns the RF core: its restore path (RestoreRx()) will
            // honor rx_requested_ and leave the radio closed.
            return true;
        }
        // Same teardown as Suspend(): abort the continuous RX command and close the RF client.
        rx_enabled = false;
        RF_cancelCmd(rf_handle_, rx_cmd_handle_, 0);
        return DeInit();
    }
    if (rf_handle_ != nullptr) {
        // Already receiving, or a CW/RSSI test owns the RF core and its Stop*() -> RestoreRx() will bring RX up.
        return true;
    }
    rx_enabled = true;
    return Init();
}

bool SubGHzRadio::SetMode(SettingsManager::SubGHzRadioMode mode) {
    if (mode >= SettingsManager::kNumSubGHzRadioModes) {
        // Guard against stale persisted settings holding a removed enum value (mirrors ADSBee::SetR1090PreambleMode).
        mode = SettingsManager::kSubGHzRadioModeUATRx;
    }
    if (mode == mode_) {
        return true;
    }
    SettingsManager::SubGHzRadioMode previous_mode = mode_;
    mode_ = mode;

    // Nothing to restart if the RF client is closed (before Init(), Suspend()ed, user-disabled) or a CW/RSSI test
    // owns the RX command: Init()/RestoreRx() reads mode_ when reception next comes up.
    if (rf_handle_ == nullptr || !rx_enabled) {
        return true;
    }

    // syncWord1 is only read when CMD_PROP_RX_ADV starts, and re-posting the aborted RF_cmdPropRxAdv without an
    // RF_close/RF_open cycle is rejected with PROP_ERROR_PAR (see StartRssiScan()), so tear the client down and
    // rebuild it exactly like Suspend()/Resume(). Clear the stale DONE_ABORT status first so Update() can't
    // misread it as "RX ended" and double-post before the RF core marks the new command PENDING. The aborted command
    // ends with PROP_DONE_ABORT, which HandleRxCommandEnd() re-posts while rx_enabled is set, and RF_close() then
    // waits for that command forever: clear rx_enabled first, as Suspend() does.
    rx_enabled = false;
    RF_cancelCmd(rf_handle_, rx_cmd_handle_, 0);
    DeInit();
    ((RF_Op*)&RF_cmdPropRxAdv)->status = IDLE;
    rx_enabled = true;
    if (!Init()) {
        CONSOLE_ERROR("SubGHzRadio::SetMode", "Failed to restart RX in mode %s.",
                      SettingsManager::kSubGHzModeStrs[mode_]);
        // Roll back so GetMode() (and therefore AT+SUBG_MODE? / AT+SETTINGS=SAVE) reflects the mode the radio will
        // actually come up in the next time Init()/RestoreRx() runs.
        mode_ = previous_mode;
        return false;
    }
    return true;
}

bool SubGHzRadio::HandlePacketRx(rfc_dataEntryPartial_t* filled_entry) {
    /* Handle the packet data, located at &currentDataEntry->data:
     * - Length is the first two bytes with the current configuration
     * - Data starts from the second byte */
    // rfc_dataEntryPartial_t *filled_entry = (rfc_dataEntryPartial_t *)rx_data_queue.pLastEntry;
    uint8_t* buf = (uint8_t*)(&filled_entry->rxData);
    uint16_t rx_data_bytes_after_len =
        buf[0] | (buf[1] << 8);  // 2-Byte length is packaged LSB first (little endian). Includes appended bytes.
    uint16_t packet_len_bytes = rx_data_bytes_after_len - kPartialDataEntryNumAppendedBytes - kPacketHeaderSizeBytes;
    // Note that filled_entry->nextIndex should == packet_len_bytes + kPartialDataEntryNumAppendedBytes.
    uint8_t packet_sync_ls4 = buf[2] & 0x0F;  // Last 4 bits of sync word are the first 4 bits of the payload.
    uint8_t* packet_data = buf + kPartialDataEntryPayloadLenSzBytes + kPacketHeaderSizeBytes;

    if (packet_len_bytes > kRxPacketMaxLenBytes || packet_len_bytes == 0) {
        return false;
    }

    // Appended Bytes (no CRC)
    //------------------------------------------
    // | RSSI | TS0 | TS1 | TS2 | TS3 | Status |
    //------------------------------------------
    int8_t rssi_dbm = static_cast<int8_t>(packet_data[packet_len_bytes]);
    uint32_t timestamp = packet_data[packet_len_bytes + 1] | (packet_data[packet_len_bytes + 2] << 8) |
                         (packet_data[packet_len_bytes + 3] << 16) | (packet_data[packet_len_bytes + 4] << 24);
    int8_t status = static_cast<int8_t>(packet_data[packet_len_bytes + kPartialDataEntryNumAppendedBytes - 1]);
    static_assert(kPartialDataEntryNumAppendedBytes == 6);  // This section is hardcoded to match the appended bytes.

    switch (rx_format) {
        case kRxFormatADSL:
            // The header byte is the first chip byte.
            return HandleADSLPacketRx(buf + kPartialDataEntryPayloadLenSzBytes,
                                      packet_len_bytes + kPacketHeaderSizeBytes, rssi_dbm, timestamp);
        case kRxFormatUAT:
        default:
            return HandleUATPacketRx(packet_data, packet_len_bytes, rssi_dbm, timestamp);
    }
}

bool SubGHzRadio::HandleADSLPacketRx(const uint8_t* chips, uint16_t num_chip_bytes, int8_t rssi_dbm,
                                     uint32_t timestamp) {
    if (num_chip_bytes > RawADSLPacket::kMaxChipBytes) {
        return false;
    }
    // Erasure repair and the CRC check wait for the decoder's main loop pass; a bad length byte still goes there as
    // an empty packet so it is logged as invalid.
    RawADSLPacket raw_packet;
    raw_packet.ManchesterDecode(chips, num_chip_bytes);
    raw_packet.sigs_dbm = rssi_dbm;
    raw_packet.channel = adsl_channel;
    raw_packet.mlat_48mhz_64bit_counts = timestamp;
    adsbee.aircraft_dictionary.RecordADSLMetrics(1, 0);
    sub_ghz_packet_decoder.raw_sub_ghz_packet_queue.Enqueue(raw_packet);
    return true;
}

bool SubGHzRadio::HandleUATPacketRx(uint8_t* packet_data, uint16_t packet_len_bytes, int8_t rssi_dbm,
                                    uint32_t timestamp) {
    // Dispatch on the entry-derived, bounds-checked packet_len_bytes -- NOT the volatile
    // current_packet_len_bytes written by the RF_EventNDataWritten handler. RF events coalesce and
    // arrive via two different SWI objects, so that global is routinely stale here (it can already
    // hold the NEXT packet's length before this one is consumed). A stale 552 would misclassify an
    // ADS-B reception as an uplink -- overflowing RawSubGHzPacket's copy in the worst case, and
    // costing a multi-ms Reed-Solomon decode of garbage in the main loop even in the best case.
    if (packet_len_bytes != static_cast<uint16_t>(current_packet_len_bytes)) {
        uat_len_mismatch_count = uat_len_mismatch_count + 1;
    }
    if (strict_uat_timing_ &&
        !UATRxStart::StampIsPrecise(kRxStartTiming, packet_len_bytes == RawUATUplinkPacket::kUplinkMessageNumBytes,
                                    ended_rx_start_, timestamp)) {
        timestamp = 0;  // 0 = unstamped.
    }
    switch (packet_len_bytes) {
        case RawSubGHzPacket::kUATShortADSBMessageNumBytes:
        case RawSubGHzPacket::kUATLongADSBMessageNumBytes: {
            RawSubGHzPacket raw_packet = RawSubGHzPacket(packet_data, packet_len_bytes);
            raw_packet.sigs_dbm = rssi_dbm;
            raw_packet.mlat_48mhz_64bit_counts = timestamp;

            adsbee.aircraft_dictionary.RecordSubGHzMetrics(1, 0, 0, 0);
            sub_ghz_packet_decoder.raw_sub_ghz_packet_queue.Enqueue(raw_packet);
            break;
        }
        case RawUATUplinkPacket::kUplinkMessageNumBytes: {
            if (!UplinkRxEnabled()) {
                // Uplink RX is disabled at the RF core (syncWord1 = 0), but a corrupted sync LS4 nibble on an ADS-B
                // sync, or a packet already in flight during a mode switch, can still land here. Drop it.
                return false;
            }
            RawUATUplinkPacket raw_packet = RawUATUplinkPacket(packet_data, packet_len_bytes);
            raw_packet.sigs_dbm = rssi_dbm;
            raw_packet.mlat_48mhz_64bit_counts = timestamp;

            adsbee.aircraft_dictionary.RecordSubGHzMetrics(0, 0, 1, 0);
            if (!sub_ghz_packet_decoder.raw_uat_uplink_packet_queue.Enqueue(raw_packet)) {
                sub_ghz_packet_decoder.num_raw_uat_uplink_packets_dropped =
                    sub_ghz_packet_decoder.num_raw_uat_uplink_packets_dropped + 1;
            }
            break;
        }
        default: {
            // Unrecognized packet length, skip. Don't print here since it's in the interrupt context.
            return false;
        }
    }

    return true;
}

bool SubGHzRadio::PostPacketRx(bool exact) {
    // Start immediately while an RSSI scan owns the receive command (rx_enabled is false): nothing restarts a command
    // that missed its start time then.
    exact = exact && rx_format == kRxFormatUAT && rx_enabled;
    if (exact) {
        // pastTrig = 0: a start time already past when the RF core gets the command ends it with ERROR_PAST_START.
        RF_cmdPropRxAdv.startTrigger.triggerType = TRIG_ABSTIME;
        RF_cmdPropRxAdv.startTrigger.pastTrig = 0;
        rx_start_.rat = RF_getCurrentTime() + kRxStartTiming.lead_rat;
        RF_cmdPropRxAdv.startTime = rx_start_.rat;
    } else {
        RF_cmdPropRxAdv.startTrigger.triggerType = TRIG_NOW;
        RF_cmdPropRxAdv.startTime = 0;
    }
    // The RF driver hands the command to the RF core before RF_postCmd() returns while the core is on.
    rx_cmd_handle_ = RF_postCmd(rf_handle_, (RF_Op*)&RF_cmdPropRxAdv, RF_PriorityNormal, rf_cmd_callback, kRxEventMask);
    rx_start_.exact =
        exact && UATRxStart::StartIsExact(rx_start_.rat, RF_getCurrentTime(), kRxStartTiming.min_margin_rat);
    return rx_cmd_handle_ >= 0;
}

bool SubGHzRadio::StartPacketRx() {
    last_rx_start_timestamp_ms_ = get_time_since_boot_ms();
    rx_restart_status_ = 0;
    if (!PostPacketRx(true)) {
        CONSOLE_ERROR("SubGHzRadio::Init", "Failed to post command PROP_RX: returned code %d.", rx_cmd_handle_);
        return false;  // Failed to post command PROP_RX.
    }
    return true;
}

#ifdef HARDWARE_UNIT_TESTS
#ifdef ADSBEE_DEBUG_BUILD
// Handle for the CW test command so it can be cancelled by StopCWTest().
static RF_CmdHandle cw_test_cmd_handle = -1;
#endif
// CMD_FS frequency saved before the CW test retunes the synth, so RX can be restored to the UAT
// default (978 MHz) afterward. Initialized to the smartrf default in case Stop runs without Start.
static uint16_t saved_fs_frequency = 0x03D2;  // 978 MHz.
static uint16_t saved_fs_fract = 0;

#ifdef ADSBEE_DEBUG_BUILD
bool SubGHzRadio::StartCWTest(uint32_t freq_mhz) {
    // CMD_FS / CMD_TX_TEST need an open RF client. If the receiver is user-disabled (RF client closed), open it
    // now; the RX command Init() posts is cancelled immediately below, and StopCWTest() -> RestoreRx() honors the
    // disabled state afterward.
    if (rf_handle_ == nullptr && !Init()) {
        CONSOLE_ERROR("SubGHzRadio::StartCWTest", "Failed to open the RF client.");
        return false;
    }
    // Stop normal reception and prevent Update() from restarting it while the carrier is on. Use an
    // abrupt abort (mode 0): a graceful abort waits for a stopping boundary that never comes for the
    // continuous RX command, leaving it stuck in the command queue.
    rx_enabled = false;
    RF_cancelCmd(rf_handle_, rx_cmd_handle_, 0);

    // Remember the current synth frequency so StopCWTest() can restore normal reception.
    saved_fs_frequency = RF_cmdFs.frequency;
    saved_fs_fract = RF_cmdFs.fractFreq;

    // Retune the synthesizer to the requested CW frequency (frequency field is in whole MHz).
    RF_cmdFs.frequency = (uint16_t)freq_mhz;
    RF_cmdFs.fractFreq = 0;
    RF_EventMask fs_ret = RF_runCmd(rf_handle_, (RF_Op*)&RF_cmdFs, RF_PriorityNormal, nullptr, 0);
    if (fs_ret != RF_EventLastCmdDone) {
        CONSOLE_ERROR("SubGHzRadio::StartCWTest", "Failed to set frequency to %lu MHz.", (unsigned long)freq_mhz);
        // Retune back to the saved frequency and restart normal reception so a failed start doesn't
        // leave the radio disabled until reboot. cw_test_cmd_handle is still -1, so StopCWTest() just
        // performs the synth-restore + RX-reinit path.
        StopCWTest();
        return false;
    }

    // CMD_TX_TEST with bUseCw=1 emits an unmodulated carrier; TRIG_NEVER end trigger keeps it on indefinitely.
    static rfc_CMD_TX_TEST_t cw_test_cmd;
    memset(&cw_test_cmd, 0, sizeof(cw_test_cmd));
    cw_test_cmd.commandNo = CMD_TX_TEST;
    cw_test_cmd.startTrigger.triggerType = TRIG_NOW;
    cw_test_cmd.condition.rule = COND_NEVER;  // No follow-on command.
    cw_test_cmd.config.bUseCw = 1;            // Unmodulated continuous wave.
    cw_test_cmd.config.bFsOff = 0;            // Leave the synth on after the command.
    cw_test_cmd.txWord = 0xAAAA;
    cw_test_cmd.endTrigger.triggerType = TRIG_NEVER;  // Run until cancelled.

    cw_test_cmd_handle = RF_postCmd(rf_handle_, (RF_Op*)&cw_test_cmd, RF_PriorityNormal, nullptr, 0);
    if (cw_test_cmd_handle < 0) {
        CONSOLE_ERROR("SubGHzRadio::StartCWTest", "Failed to post CMD_TX_TEST: returned code %d.", cw_test_cmd_handle);
        // Don't leave a negative error code masquerading as a valid handle, then retune back and
        // restart normal reception so the synth isn't left retuned with RX stopped.
        cw_test_cmd_handle = -1;
        StopCWTest();
        return false;
    }

    // A valid handle only proves the command was queued; poll until the RF core reports it ACTIVE
    // (carrier keyed) so a rejected CMD_TX_TEST fails loudly instead of silently not transmitting.
    // Mirrors the LR2021 StartCwTone() chip_mode == kTx verification.
    uint16_t cw_status = IDLE;
    for (uint32_t elapsed_ms = 0; elapsed_ms < kCWTestStartTimeoutMs; elapsed_ms++) {
        cw_status = ((volatile RF_Op*)&cw_test_cmd)->status;
        if (cw_status != IDLE && cw_status != PENDING) {
            break;
        }
        usleep(1000);
    }
    if (cw_status != ACTIVE) {
        CONSOLE_ERROR("SubGHzRadio::StartCWTest", "CMD_TX_TEST failed to key the carrier: status 0x%04X.", cw_status);
        StopCWTest();
        return false;
    }
    return true;
}

bool SubGHzRadio::StopCWTest() {
    if (cw_test_cmd_handle >= 0) {
        // Abrupt abort (mode 0): the endless CW (TRIG_NEVER) has no graceful stopping boundary, so a
        // graceful abort would never complete and would leave the command stuck in the queue.
        RF_cancelCmd(rf_handle_, cw_test_cmd_handle, 0);
        cw_test_cmd_handle = -1;
    }
    // Fully reset the RF client to guarantee an empty command queue before re-posting RX (RF_close
    // pends on all queued commands), mirroring the LR2021 DeInit()/Init() restore path.
    DeInit();
    RF_cmdFs.frequency = saved_fs_frequency;
    RF_cmdFs.fractFreq = saved_fs_fract;  // Restore the pre-test frequency before Init() re-runs CMD_FS.
    return RestoreRx();  // Leaves the RF client closed if the receiver is user-disabled.
}

#endif  // ADSBEE_DEBUG_BUILD

bool SubGHzRadio::StartRssiScan(uint32_t freq_mhz) {
    // Stop normal reception and prevent Update() from restarting it while the scan owns the RX
    // command. Abrupt abort (mode 0) for the same reason as StartCWTest(). The RF client may already be
    // closed if the receiver is user-disabled; Init() below opens it either way.
    rx_enabled = false;
    if (rf_handle_ != nullptr) {
        RF_cancelCmd(rf_handle_, rx_cmd_handle_, 0);
    }
    // Fully reset the RF client before restarting RX at the scan frequency: reposting the aborted
    // RF_cmdPropRxAdv without the RF_close/RF_open cycle is rejected by the RF core with
    // PROP_ERROR_PAR. Init() rebuilds the data-entry queue and re-runs CMD_FS, mirroring the
    // StopCWTest()/Resume() restore paths.
    DeInit();

    // Remember the current synth frequency so StopRssiScan() can restore normal reception, then
    // retune to the requested frequency (frequency field is in whole MHz) for Init()'s CMD_FS run.
    saved_fs_frequency = RF_cmdFs.frequency;
    saved_fs_fract = RF_cmdFs.fractFreq;
    RF_cmdFs.frequency = (uint16_t)freq_mhz;
    RF_cmdFs.fractFreq = 0;

    // Clear stale status so the ACTIVE poll below can't misread a leftover DONE/ERROR value.
    ((RF_Op*)&RF_cmdPropRxAdv)->status = IDLE;
    rssi_scan_rx_restart_count = 0;

    // RF_getRssi() only returns valid data while the RF core is executing an RX command, so bring
    // the radio back up (RF_open + CMD_FS + packet RX) at the scan frequency.
    if (!Init()) {
        CONSOLE_ERROR("SubGHzRadio::StartRssiScan", "Failed to restart RX at %lu MHz.", (unsigned long)freq_mhz);
        // Best-effort restore at the original frequency. Don't use StopRssiScan() here: if Init()
        // failed at RF_open, rf_handle_ is null and StopRssiScan()'s RF_cancelCmd would misuse it.
        RF_cmdFs.frequency = saved_fs_frequency;
        RF_cmdFs.fractFreq = saved_fs_fract;
        RestoreRx();
        return false;
    }

    // A valid handle only proves the command was queued; poll until the RF core reports it ACTIVE
    // (receiver listening) so a rejected RX command fails loudly instead of silently returning
    // RF_GET_RSSI_ERROR_VAL forever.
    uint16_t rx_status = IDLE;
    for (uint32_t elapsed_ms = 0; elapsed_ms < kCWTestStartTimeoutMs; elapsed_ms++) {
        rx_status = ((volatile RF_Op*)&RF_cmdPropRxAdv)->status;
        if (rx_status != IDLE && rx_status != PENDING) {
            break;
        }
        usleep(1000);
    }
    if (rx_status != ACTIVE) {
        CONSOLE_ERROR("SubGHzRadio::StartRssiScan", "RX command failed to start: status 0x%04X.", rx_status);
        StopRssiScan();
        return false;
    }
    return true;
}

int8_t SubGHzRadio::ReadRssiDbm() {
    if (rf_handle_ == nullptr) {
        return RF_GET_RSSI_ERROR_VAL;
    }
    // The scan reads RSSI while the normal packet-RX command runs, and the RF core only reports RSSI while an RX
    // command is executing. That command ends whenever the RF core thinks it received a packet (bRepeatOk=0) or
    // hits an RX buffer error -- easy under a strong carrier, which is exactly what a scan is used to observe --
    // and Update() won't re-arm it while rx_enabled is false. Re-post it here so RSSI stays live instead of
    // freezing on the last valid sample. Re-posting after a natural end is fine (Update() does exactly this in
    // normal operation); only re-posting after an *abort* needs the RF_close/RF_open cycle. Clear the stale
    // DONE/ERROR status first so the next poll can't misread it before the RF core marks the new command PENDING.
    volatile RF_Op* rx_op = (volatile RF_Op*)&RF_cmdPropRxAdv;  // Status is written by the RF core.
    uint16_t status = rx_op->status;
    if (status != IDLE && status != PENDING && status != ACTIVE) {
        rssi_scan_rx_restart_count++;
        rx_op->status = IDLE;
        if (!StartPacketRx()) {
            return RF_GET_RSSI_ERROR_VAL;
        }
    }
    return RF_getRssi(rf_handle_);
}

bool SubGHzRadio::StopRssiScan() {
    if (rf_handle_ != nullptr) {
        RF_cancelCmd(rf_handle_, rx_cmd_handle_, 0);
    }
    // Fully reset the RF client to guarantee an empty command queue before re-posting RX, mirroring
    // StopCWTest().
    DeInit();
    RF_cmdFs.frequency = saved_fs_frequency;
    RF_cmdFs.fractFreq = saved_fs_fract;  // Restore the pre-scan frequency before Init() re-runs CMD_FS.
    return RestoreRx();  // Leaves the RF client closed if the receiver is user-disabled.
}
#endif

void SubGHzRadio::HandleRxCommandEnd() {
    uint16_t rx_status = ((volatile RF_Op*)&RF_cmdPropRxAdv)->status;
    ended_rx_start_ = rx_start_;
    if (rx_enabled) {
        if ((rx_status & 0xFF00) == (PROP_DONE_OK & 0xFF00) && PostPacketRx(true)) {
            return;
        }
        if (rx_status == ERROR_PAST_START && PostPacketRx(false)) {
            return;  // Missed the start time: restarted immediately, with imprecise stamps.
        }
    }
    rx_restart_status_ = rx_status;
}

bool SubGHzRadio::Update() {
    if (!rx_enabled || rf_handle_ == nullptr) {
        return true;  // Not receiving, or the RF client is closed (user-disabled / failed Init): nothing to restart.
    }

    // The RF callback restarts reception itself unless the command ended with an error or could not be posted.
    uint16_t rx_status = rx_restart_status_;
    if (rx_status == 0) {
        return true;
    }
    // Compare the status class (high byte) exactly: PROP_DONE_* = 0x34xx, PROP_ERROR_* = 0x38xx.
    if ((rx_status & 0xFF00) == (PROP_ERROR_PAR & 0xFF00)) {
        char* error_str;
        switch (rx_status) {
            case PROP_ERROR_PAR:
                error_str = (char*)"Illegal parameter";
                break;
            case PROP_ERROR_RXBUF:
                error_str = (char*)"No available Rx buffer at the start of a packet";
                break;
            case PROP_ERROR_RXFULL:
                error_str = (char*)"Out of Rx buffer during reception in a partial read buffer";
                break;
            case PROP_ERROR_NO_SETUP:
                error_str = (char*)"Radio was not set up in proprietary mode";
                break;
            case PROP_ERROR_NO_FS:
                error_str = (char*)"Synth was not programmed when running Rx or Tx";
                break;
            case PROP_ERROR_RXOVF:
                error_str = (char*)"Rx overflow observed during operation";
                break;
            case PROP_ERROR_TXUNF:
                error_str = (char*)"Tx underflow observed during operation";
                break;
            default:
                error_str = (char*)"Unknown error";
        }
        rx_error_restart_count++;
        CONSOLE_ERROR("SubGHzRadio::Update", "PROP_RX threw error (0x%x): %s. Restarting.", rx_status, error_str);
    }
    StartPacketRx();

    return true;
}