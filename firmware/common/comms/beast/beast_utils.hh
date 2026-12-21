#pragma once

#include "mode_s_packet.hh"
#include "remote_id_packet.hh"
#include "uat_packet.hh"

namespace BeastReporter {

const uint8_t kBeastEscapeChar = 0x1a;
const uint16_t kBeastMLATTimestampNumBytes = 6;

// Beast Frame Structure
// <preceded by 0x1a escape character>
// 1 Byte Frame type (does not need escape).
// 1-2 Byte RSSI (may need escape Byte).
// 6-12 Byte MLAT Timestamp (may need 6x escape Bytes).
// Mode-S data (2 bytes + escapes for Mode A/C, 7 bytes + escapes for squitter, 14 bytes + escapes for extended
// squitter)

/**
 * Mode S Packet Format
 *
 * 0x1a | frame type byte (no escapes) | timestamp | rssi | payload
 */

/**
 * UAT Packet Format
 *
 * 0x1a | 0xec (frame type UAT) | uat message type byte (no escapes) | timestamp | rssi | payload
 */

constexpr uint16_t kModeSBeastFrameMaxLenBytes =
    1 /* Frame Type */ + 2 * 6 /* MLAT timestamp + escapes */ + 2 /* RSSI + escape */ +
    2 * RawModeSPacket::kExtendedSquitterPacketLenBytes /* Longest Mode S data + escapes */;  // [Bytes]
constexpr uint16_t kUATADSBBeastFrameMaxLenBytes = 1 /* Frame Type */ + 1 /* UAT Message Type */ +
                                                   2 * 6 /* MLAT timestamp + escapes */ + 2 /* RSSI + escape */ +
                                                   2 * RawSubGHzPacket::kMaxPacketNumBytes;  // [Bytes]
constexpr uint16_t kUATUplinkBeastFrameMaxLenBytes = 1 /* Frame Type */ + 1 /* UAT Message Type */ +
                                                     2 * 6 /* MLAT timestamp + escapes */ + 2 /* RSSI + escape */ +
                                                     2 * RawUATUplinkPacket::kUplinkMessageNumBytes;  // [Bytes]

/**
 * Remote ID Packet Format (ADSBee Beast extensions (2026-11-06), feeds that agreed on kBeastCapRemoteID)
 *
 * 0x1a | 0xef | transport letter (no escapes) | timestamp | signal | source MAC | ODID message or pack
 * The ODID bytes bound the frame: one 25-byte message, or a pack of 3 + 25 * n bytes (n = 1-9).
 */
constexpr uint16_t kRemoteIDBeastFrameMaxLenBytes =
    1 /* 0x1a */ + 1 /* Frame Type */ + 1 /* Transport */ +
    2 * (6 /* Timestamp */ + 1 /* Signal */ + 6 /* MAC */ + RawRemoteIDPacket::kMaxPayloadLenBytes);  // [Bytes]
constexpr uint8_t kRemoteIDMaxMessagesInPack = 9;

/**
 * ADS-L Packet Format (ADSBee Beast extensions (2026-11-06), feeds that agreed on kBeastCapADSL)
 *
 * 0x1a | 0xed | channel letter (no escapes) | timestamp | signal | repaired erasures | L | L on-air bytes
 * The on-air bytes follow the sync word: length byte L (1-31), then header, data and CRC.
 */
constexpr uint8_t kADSLMaxOnAirLenBytes = 31;
constexpr uint16_t kADSLBeastFrameMaxLenBytes = 1 /* 0x1a */ + 1 /* Frame Type */ + 1 /* Channel */ +
                                                2 * (6 /* Timestamp */ + 1 /* Signal */ + 1 /* Repaired */ +
                                                     1 /* L */ + kADSLMaxOnAirLenBytes);  // [Bytes]
constexpr uint8_t kADSLRepairedUnknown = 0xff;

// Signal byte with no level. The signal byte of every frame type is the Beast power byte.
constexpr uint8_t kBeastNoLevelPowerByte = 0x00;

/**
 * Capabilities check (ADSBee Beast extensions (2026-11-06), 0xe5). Every TCP Beast feed sends a query right after 0xe4.
 * A server that answers within kBeastCapsAnswerTimeoutMs gets the agreed frames (query bits AND answer bits) from the
 * moment the answer is read; any other server gets plain Beast.
 *
 * 0x1a | 0xe5 | 'Q' / 'A' | 0x80 | version | 0x80 | bits 0-6 | 0x80 | bits 7-13. Never contains 0x1a.
 */
constexpr uint16_t kBeastCapGPSTime = 1 << 0;        // 0xe6 GPS time sync frames (one per labeled PPS edge).
constexpr uint16_t kBeastCapADSL = 1 << 1;           // 0xed ADS-L frames.
constexpr uint16_t kBeastCapRemoteID = 1 << 2;       // 0xef Remote ID frames.
constexpr uint16_t kBeastCapUATModeSClock = 1 << 3;  // 0xec with upper-case S / L / U: timestamp on the Mode S clock.
constexpr uint16_t kBeastCapsKnown = kBeastCapGPSTime | kBeastCapADSL | kBeastCapRemoteID | kBeastCapUATModeSClock;
// Bits this firmware may put in a query. kBeastCapADSL waits for ADS-L receive (#409), kBeastCapUATModeSClock for UAT
// timestamps on the Mode S clock (#428); their writers are ready.
constexpr uint16_t kBeastCapsSendable = kBeastCapGPSTime | kBeastCapRemoteID;
// Every feed of one protocol gets the same Beast frames, built once. Upper-case UAT would change them per feed.
static_assert(!(kBeastCapsSendable & kBeastCapUATModeSClock),
              "Offering upper-case UAT needs its own Beast batch for the feeds that agree on it (ReportBeast).");
/**
 * The bits a Beast feed's query offers (within kBeastCapsSendable): Remote ID while its receiver is on, GPS time while
 * GNSS is enabled (on a board with a PPS input).
 */
constexpr uint16_t CapsToOffer(bool remote_id_rx_enabled, bool gnss_enabled_with_pps) {
    return ((remote_id_rx_enabled ? kBeastCapRemoteID : 0) | (gnss_enabled_with_pps ? kBeastCapGPSTime : 0)) &
           kBeastCapsSendable;
}

// The version byte of the 0xe5 frame: a field of the wire format, not a document version.
constexpr uint8_t kBeastCapsVersion = 1;
constexpr uint16_t kBeastCapsFrameLenBytes = 6;
constexpr uint32_t kBeastCapsAnswerTimeoutMs = 5000;

/**
 * GPS Time Sync Format (ADSBee Beast extensions, 0xe6, feeds that agreed on kBeastCapGPSTime)
 * 0x1a | 0xe6 | 'P' | ts6 | sub1 | utc5 | flags1 | rate3
 * ts6 + sub1/256: 12 MHz count of the PPS edge of UTC second utc5 (POSIX), on the Mode S clock. flags1: 0x80 always
 * (never escaped), 0x01 step (the fit restarted since the last frame). rate3: signed ppb of the 12 MHz counter against
 * GNSS time, 0x800000 = unknown. ts6, sub1, utc5 and rate3 are escaped.
 */
constexpr char kGPSTimeLetterPPS = 'P';
constexpr uint8_t kGPSTimeFlagsAlways = 0x80;
constexpr uint8_t kGPSTimeFlagStep = 0x01;
constexpr int32_t kGPSTimeRateMax = 0x7FFFFF;
constexpr uint16_t kGPSTimeBeastFrameMaxLenBytes = 2 + 1 + 2 * 15 + 1;  // [Bytes] 34

constexpr uint16_t kUuidNumChars = 36;
constexpr uint16_t kReceiverIDLenBytes = 8;  // readsb's 0xe3 receiver ID: the first 8 bytes of the feed UUID.

enum BeastFrameType {
    kBeastFrameTypeInvalid = 0x0,
    kBeastFrameTypeIngestId = 0xe3,  // Used by readsb for forwarding messages internally.
    kBeastFrameTypeFeedId = 0xe4,    // Used by readsb for establishing a feed with a UUID.
    kBeastFrameTypeUAT =
        0xec,  // Used for encapsulated UAT ADSB short messages, UAT ADSB long messages, and UAT uplink messages.
    kBeastFrameTypeCapabilities = 0xe5,  // readsbee: capabilities query and answer.
    kBeastFrameTypeGPSTime = 0xe6,       // readsbee: GPS time sync (PPS edge on the Mode S clock).
    kBeastFrameTypeADSL = 0xed,          // readsbee: ADS-L packet.
    kBeastFrameTypeRemoteID = 0xef,      // readsbee: Broadcast Remote ID (ASTM F3411) message or message pack.
    kBeastFrameTypeModeAC = 0x31,  // Note: This is not used, since I'm assuming it does NOT refer to DF 4,5.
    kBeastFrameTypeModeSShort = 0x32,
    kBeastFrameTypeModeSLong = 0x33
};

enum UATMessageTypeChar : char {
    kUATMessageTypeADSBShort = 's',
    kUATMessageTypeADSBLong = 'l',
    kUATMessageTypeUplink = 'u',
    // Upper case (kBeastCapUATModeSClock): the timestamp is on the Mode S clock, 0 = not synced yet.
    kUATMessageTypeADSBShortModeSClock = 'S',
    kUATMessageTypeADSBLongModeSClock = 'L',
    kUATMessageTypeUplinkModeSClock = 'U'
};

// ADS-L channel. Always upper case: the timestamp is on the Mode S clock, 0 = not synced yet.
enum ADSLChannelChar : char { kADSLChannel868_2 = 'A', kADSLChannel868_4 = 'B', kADSLChannelUnknown = 'X' };

// 'C' is reserved (was the confirm frame).
enum BeastCapsLetter : char { kBeastCapsQuery = 'Q', kBeastCapsAnswer = 'A' };

// Remote ID link, lower case: the timestamp is not on the Mode S clock (0). Upper case (letter & ~0x20): it is.
enum RemoteIDTransportChar : char {
    kRemoteIDTransportBT4Legacy = 'b',
    kRemoteIDTransportBT5Coded = 'c',
    kRemoteIDTransportBT5Extended1M = 'e',
    kRemoteIDTransportWiFiBeacon = 'w',
    kRemoteIDTransportWiFiNaN = 'n'
};

/**
 * Returns the Beast frame type corresponding to a RawModeSPacket.
 * NOTE: kBeastFrameTypeModeAC is not used, since ADSBee only decodes Mode S.
 * @param[in] packet RawModeSPacket to get the downlink format from.
 * @retval BeastFrameType corresponding the packet, or kBeastFrameTypeInvalid if it wasn't recognized.
 */
BeastFrameType GetBeastFrameType(RawModeSPacket packet);

/**
 * Writes the specified number of bytes from from_buf to to_buf, adding 0x1a escape characters as necessary.
 * @param[out] to_buf Buffer to write to.
 * @param[in] from_buf Buffer to read from.
 * @param[in] from_buf_num_bytes Number of Bytes to write, not including escape characters that will be added.
 * @retval Number of bytes (including escapes) that were written to to_buf.
 */
uint16_t WriteBufferWithBeastEscapes(uint8_t to_buf[], const uint8_t from_buf[], uint16_t from_buf_num_bytes);

/**
 * Writes the 0xe4 frame that starts a feed: the feed's UUID as 36 ASCII characters.
 * @param[in] receiver_id 16-byte UUID, MSB first.
 * @retval Number of bytes written (2 + kUuidNumChars).
 */
uint16_t BuildFeedStartFrame(uint8_t *beast_frame_buf, const uint8_t *receiver_id);

/**
 * Writes the Beast power byte for a level in dBm: 61-entry table over -100 to -40 dBm, INT16_MIN (no level) as 0.
 * @retval Number of bytes written, including the escape.
 */
uint16_t WriteRSSIdBmAsBeastPowerLevel(uint8_t *buf, int16_t rssi_dbm);

/**
 * Converts a DecodedModeSPacket payload to a data buffer in Mode S Beast output format.
 * @param[out] beast_frame_buf Pointer to byte buffer to fill with payload.
 * @param[in] packet Reference to DecodedModeSPacket to convert.
 * @retval Number of bytes written to beast_frame_buf.
 */
uint16_t BuildModeSBeastFrame(uint8_t *beast_frame_buf, const DecodedModeSPacket &packet);

/**
 * Sends an Ingest Beast frame (0xe3) with an 8-Byte receiver ID prepended. This type of frame is used by readsb when
 * forwarding messages internally. For feeding, see BuildModeSBeastFrame.
 * @param[out] beast_frame_buf Pointer to byte buffer to fill with payload.
 * @param[in] packet Reference to DecodedModeSPacket to convert.
 * @param[in] receiver_id Pointer to the feed UUID; its first kReceiverIDLenBytes are sent.
 * @retval Number of bytes written to beast_frame_buf.
 */
uint16_t BuildModeSIngestBeastFrame(uint8_t *beast_frame_buf, const DecodedModeSPacket &packet,
                                    const uint8_t *receiver_id);

/**
 * Write a UAT ADSB frame.
 * @param[out] beast_frame_buf Pointer to byte buffer to fill with payload.
 * @param[in] packet Reference to RawSubGHzPacket to write to the buffer. Takes the raw packet (not the decoded one) so
 * that callers holding raw packets don't trigger an implicit DecodedUATADSBPacket construction (a full RS decode on
 * FEC-capable platforms) just to build a frame.
 * @param[in] caps Agreed capability bits of the feed; 0 for plain Beast. kBeastCapUATModeSClock only changes the letter:
 * set it only when the packet's timestamp is on the Mode S clock.
 * @retval Number of bytes written to beast_frame_buf.
 */
uint16_t BuildUATADSBBeastFrame(uint8_t *beast_frame_buf, const RawSubGHzPacket &packet, uint16_t caps = 0);

/**
 * Write a UAT uplink frame.
 * @param[out] beast_frame_buf Pointer to byte buffer to fill with payload.
 * @param[in] packet Reference to RawUATUplinkPacket to write to the buffer. Takes the raw packet (not the decoded one)
 * so that callers holding raw packets don't trigger an implicit DecodedUATUplinkPacket construction (6 RS block
 * decodes on FEC-capable platforms) just to build a frame.
 * @param[in] caps As for BuildUATADSBBeastFrame.
 * @retval Number of bytes written to beast_frame_buf.
 */
uint16_t BuildUATUplinkBeastFrame(uint8_t *beast_frame_buf, const RawUATUplinkPacket &packet, uint16_t caps = 0);

/**
 * Write an ADS-L frame (0xed).
 * @param[out] beast_frame_buf Buffer of at least kADSLBeastFrameMaxLenBytes.
 * @param[in] channel Channel letter (ADSLChannelChar).
 * @param[in] mlat_12mhz_counter Timestamp on the Mode S clock, 0 if not synced yet.
 * @param[in] rssi_dbm Signal level in dBm, INT16_MIN if unknown.
 * @param[in] repaired Manchester erasures repaired against the CRC, kADSLRepairedUnknown if unknown.
 * @param[in] onair Bytes after the sync word: length byte L (1-31), then L bytes through the CRC.
 * @param[in] onair_len_bytes Bytes at onair; must be 1 + L.
 * @retval Number of bytes written, or 0 if the on-air bytes are out of bounds.
 */
uint16_t WriteADSLBeastFrame(uint8_t *beast_frame_buf, ADSLChannelChar channel, uint64_t mlat_12mhz_counter,
                             int16_t rssi_dbm, uint8_t repaired, const uint8_t *onair, uint16_t onair_len_bytes);

/**
 * Length of an ODID message or pack from its first bytes, or 0 if it is out of bounds or longer than len.
 */
uint16_t RemoteIDODIDLenBytes(const uint8_t *odid, uint16_t len);

/**
 * Write a Remote ID frame (0xef).
 * @param[out] beast_frame_buf Buffer of at least kRemoteIDBeastFrameMaxLenBytes.
 * @param[in] transport Transport letter (RemoteIDTransportChar; upper case only with a Mode S clock timestamp).
 * @param[in] mlat_12mhz_counter Timestamp; 0 with a lower-case letter (not on the Mode S clock).
 * @param[in] rssi_dbm Signal level in dBm, INT16_MIN if unknown.
 * @param[in] mac Source address in display order (most significant byte first).
 * @param[in] odid ODID message or pack; only the bytes its header bounds are sent.
 * @param[in] odid_len_bytes Bytes available at odid.
 * @retval Number of bytes written, or 0 if the ODID bytes are out of bounds.
 */
uint16_t WriteRemoteIDBeastFrame(uint8_t *beast_frame_buf, char transport, uint64_t mlat_12mhz_counter,
                                 int16_t rssi_dbm, const uint8_t mac[6], const uint8_t *odid, uint16_t odid_len_bytes);

/**
 * Write a Remote ID frame (0xef) from a received packet. With a timestamp (mlat_48mhz_64bit_counts, ESP32 synced to
 * the MLAT clock) the letter is upper case and ts6 the 12 MHz Mode S counter; without one, lower case and ts6 = 0.
 * @retval Number of bytes written, or 0 if the transport is unknown or the ODID bytes are out of bounds.
 */
uint16_t BuildRemoteIDBeastFrame(uint8_t *beast_frame_buf, const RawRemoteIDPacket &packet);

/**
 * Write a GPS time sync frame (0xe6 'P') for a labeled PPS edge.
 * @param[out] buf Buffer of at least kGPSTimeBeastFrameMaxLenBytes.
 * @param[in] edge_mlat_48mhz_counts PPS edge on the 48 MHz MLAT counter (whole counts).
 * @param[in] edge_sub_counts Fraction of a count in 1/1024.
 * @param[in] utc_seconds POSIX second of the edge.
 * @param[in] rate_ppb Counter rate against GNSS time; clamped to +-kGPSTimeRateMax.
 * @param[in] step The fit restarted since the previous frame.
 * @retval Number of bytes written.
 */
uint16_t WriteGPSTimeFrame(uint8_t *buf, uint64_t edge_mlat_48mhz_counts, uint16_t edge_sub_counts,
                           uint64_t utc_seconds, int32_t rate_ppb, bool step);

/**
 * Write a capabilities frame (0xe5). Never escaped: every byte after the letter has the high bit set.
 * @param[out] buf Buffer of at least kBeastCapsFrameLenBytes.
 * @param[in] letter Query or answer.
 * @param[in] bits Feature bits 0-13.
 * @retval kBeastCapsFrameLenBytes.
 */
uint16_t WriteCapsFrame(uint8_t *buf, BeastCapsLetter letter, uint16_t bits);

/**
 * Finds the server's answer (0x1a 0xe5 'A' ...) in what it sends back on a feed socket. Skips everything else: readsb
 * pings, Beast heartbeats, an echo of the query, unknown frames, garbage. Holds 5 bytes of state.
 */
class CapsAnswerScanner {
   public:
    /**
     * Scans received bytes. Bytes after the answer are ignored.
     * @retval True once, for the bytes that complete the answer.
     */
    bool Scan(const uint8_t *data, uint16_t len);
    bool HasAnswer() const { return has_answer_; }
    uint8_t version() const { return version_; }
    uint16_t bits() const { return bits_; }  // As sent, unknown bits included.

   private:
    enum State : uint8_t { kFindEscape, kAfterEscape, kCollecting };
    State state_ = kFindEscape;
    uint8_t num_got_ = 0;
    uint8_t got_[4] = {0};
    bool has_answer_ = false;
    uint8_t version_ = 0;
    uint16_t bits_ = 0;
};

/**
 * Capabilities check of one feed connection. Start() on connect, Receive() with what the server sends, Update() every
 * pass. An answer in time agrees on the query bits AND the answer bits, for the next frame on. Nothing is kept across
 * connections.
 */
class CapsSession {
   public:
    enum State : uint8_t {
        kPlain,    // Not checked, or no answer in time: plain Beast.
        kWaiting,  // Query sent, plain Beast until the answer.
        kAgreed    // Answer in time: frames use bits().
    };

    /**
     * Starts a connection's check.
     * @param[out] buf Buffer for the query, kBeastCapsFrameLenBytes.
     * @param[in] offered Bits this feed can send.
     * @retval Number of bytes written.
     */
    uint16_t Start(uint8_t *buf, uint16_t offered, uint32_t timestamp_ms);

    /**
     * Scans bytes from the server. An answer after kBeastCapsAnswerTimeoutMs is ignored.
     * @retval True once, when an answer arrived in time: bits() apply from the next frame on.
     */
    bool Receive(const uint8_t *data, uint16_t len, uint32_t timestamp_ms);

    // Ends the wait after kBeastCapsAnswerTimeoutMs without an answer.
    void Update(uint32_t timestamp_ms);

    void Reset() { *this = CapsSession(); }

    State state() const { return state_; }
    uint16_t offered() const { return offered_; }
    // Bits in effect for this connection's frames; 0 unless kAgreed.
    uint16_t bits() const { return bits_; }

   private:
    State state_ = kPlain;
    uint16_t offered_ = 0;
    uint16_t bits_ = 0;
    uint32_t start_timestamp_ms_ = 0;
    CapsAnswerScanner scanner_;
};

/**
 * Picks the sinks of one Beast protocol.
 * @param[in] sinks Sink descriptors with .sink and .protocol (CommsManager::ReportSinkInfo).
 * @param[out] selected The .sink of each selected descriptor; at least num_sinks entries.
 * @retval Number of sinks selected.
 */
template <typename SinkInfo, typename Protocol, typename Sink>
uint16_t SelectBeastSinks(const SinkInfo *sinks, uint16_t num_sinks, Protocol protocol, Sink *selected) {
    uint16_t num_selected = 0;
    for (uint16_t i = 0; i < num_sinks; i++) {
        if (sinks[i].protocol == protocol) selected[num_selected++] = sinks[i].sink;
    }
    return num_selected;
}

/**
 * Sends the Remote ID frames (0xef) of a reporting round to the sinks that agreed on kBeastCapRemoteID (only Beast
 * feeds have beast_caps). The frames are built once into buf; a batch that would overflow buf is sent and buf refilled.
 * @param[in] sinks Sink descriptors with .sink and .beast_caps (CommsManager::ReportSinkInfo).
 * @param[in] buf Scratch for the frames, at least kRemoteIDBeastFrameMaxLenBytes.
 * @param[out] selected Scratch, at least num_sinks entries.
 * @param[in] send bool(const Sink *sinks, uint16_t num_sinks, const uint8_t *buf, uint16_t len, uint16_t num_frames).
 * @param[in,out] num_build_failures Frames dropped (unknown transport, ODID out of bounds) are added here.
 * @retval False if a send failed or buf is too small.
 */
template <typename SinkInfo, typename Sink, typename Send>
bool ReportRemoteIDFrames(const SinkInfo *sinks, uint16_t num_sinks, const RawRemoteIDPacket *packets,
                          uint16_t num_packets, uint8_t *buf, uint16_t buf_size, Sink *selected, Send send,
                          uint16_t &num_build_failures) {
    if (num_packets == 0) return true;
    if (buf_size < kRemoteIDBeastFrameMaxLenBytes) return false;
    uint16_t num_selected = 0;
    for (uint16_t i = 0; i < num_sinks; i++) {
        if (sinks[i].beast_caps & kBeastCapRemoteID) selected[num_selected++] = sinks[i].sink;
    }
    if (num_selected == 0) return true;
    bool ret = true;
    uint16_t i = 0;
    while (i < num_packets) {
        uint16_t len = 0, num_frames = 0;
        // The builder writes without a bound, so only start a frame that is sure to fit.
        for (; i < num_packets && len + kRemoteIDBeastFrameMaxLenBytes <= buf_size; i++) {
            uint16_t frame_len = BuildRemoteIDBeastFrame(buf + len, packets[i]);
            if (frame_len == 0) {
                num_build_failures++;
                continue;
            }
            len += frame_len;
            num_frames++;
        }
        if (len > 0) ret &= send(selected, num_selected, buf, len, num_frames);
    }
    return ret;
}

/**
 * The Remote ID part of a Beast reporting round (CommsManager::ReportBeast on the ESP32). Touches packets only when a
 * sink agreed on kBeastCapRemoteID, and then only once they pass the same check as the Beast batch.
 * @param[in] packets CompositeArray::RawPackets (.header, .remote_id_packets, IsValid()).
 * @param[in] validated True if the Beast batch already checked packets this round.
 * @param[out] error_msg If packets are invalid, the reason (at least Packets::kErrorMessageMaxLen bytes), or nullptr.
 * Other parameters as ReportRemoteIDFrames().
 * @retval False if packets are invalid, a send failed or buf is too small; true if there was nothing to send.
 */
template <typename SinkInfo, typename Packets, typename Sink, typename Send>
bool ReportRemoteIDRound(const SinkInfo *sinks, uint16_t num_sinks, const Packets &packets, bool validated,
                         uint8_t *buf, uint16_t buf_size, Sink *selected, Send send, uint16_t &num_build_failures,
                         char *error_msg = nullptr) {
    bool any_sink = false;
    for (uint16_t i = 0; i < num_sinks && !any_sink; i++) any_sink = (sinks[i].beast_caps & kBeastCapRemoteID) != 0;
    if (!any_sink) return true;
    if (!validated && !packets.IsValid(error_msg)) return false;
    if (packets.header == nullptr) return false;  // IsValid() catches this; kept so no caller can skip it.
    if (packets.header->num_remote_id_packets == 0) return true;
    return ReportRemoteIDFrames(sinks, num_sinks, packets.remote_id_packets, packets.header->num_remote_id_packets, buf,
                                buf_size, selected, send, num_build_failures);
}

/**
 * Sends the GPS time sync frame (0xe6) of a new labeled PPS edge, once per seq, to the sinks that agreed on
 * kBeastCapGPSTime. The frame is built once. A seq seen before (or 0, none yet) sends nothing; a new seq is taken even
 * if no sink agreed, so a feed that agrees later starts with the next edge.
 * @param[in] sinks Sink descriptors with .sink and .beast_caps (CommsManager::ReportSinkInfo).
 * @param[in] pps_time ObjectDictionary::PPSTime (.edge_mlat_48mhz_counts, .edge_sub_counts, .utc_seconds, .rate_ppb,
 * .step, .seq).
 * @param[in,out] last_seq The seq last taken.
 * @param[out] selected Scratch, at least num_sinks entries.
 * @param[in] send bool(const Sink *sinks, uint16_t num_sinks, const uint8_t *buf, uint16_t len, uint16_t num_frames).
 * @retval False if the send failed.
 */
template <typename SinkInfo, typename PPSTime, typename Sink, typename Send>
bool ReportGPSTimeFrame(const SinkInfo *sinks, uint16_t num_sinks, const PPSTime &pps_time, uint8_t &last_seq,
                        Sink *selected, Send send) {
    if (pps_time.seq == 0 || pps_time.seq == last_seq) return true;
    last_seq = pps_time.seq;
    uint16_t num_selected = 0;
    for (uint16_t i = 0; i < num_sinks; i++) {
        if (sinks[i].beast_caps & kBeastCapGPSTime) selected[num_selected++] = sinks[i].sink;
    }
    if (num_selected == 0) return true;
    uint8_t buf[kGPSTimeBeastFrameMaxLenBytes];
    uint16_t len = WriteGPSTimeFrame(buf, pps_time.edge_mlat_48mhz_counts, pps_time.edge_sub_counts,
                                     pps_time.utc_seconds, pps_time.rate_ppb, pps_time.step != 0);
    return send(selected, num_selected, buf, len, 1);
}

}  // namespace BeastReporter
