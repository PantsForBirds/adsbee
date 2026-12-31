#pragma once

#include <cstdint>
#include <string_view>

#include "geo_utils.hh"
#include "sub_ghz_contact.hh"
#include "unit_conversions.hh"

/**
 * AT+CONTACT_TEST: simulated aircraft that circle the receiver, to try the outputs and a server without a receiver for
 * them. It makes contacts and hands them over as packets, one per call, so they take the way of received ones.
 *
 * Nothing is saved: a test ends after its time, on Stop() or with a reboot. AircraftDictionary::MayReport() keeps test
 * contacts out of outputs that could pass for real traffic.
 */
class ContactTest {
   public:
    static constexpr uint16_t kDefaultDurationS = 60;
    static constexpr uint16_t kMaxDurationS = 600;
    static constexpr uint32_t kReportIntervalMs = 1000;

    enum Outputs : uint8_t {
        kOutputsLocal = 0,  // CSBee, aircraft JSON and web map, on the device itself.
        kOutputsFeeds,      // Those on network feeds, too.
        kOutputsAll,        // Those, and MAVLink, ASTERIX and GDL90 (never GDL90 on network feeds).
        kNumOutputs
    };
    static constexpr const char* kOutputsStrs[kNumOutputs] = {"LOCAL", "FEEDS", "ALL"};

    static constexpr const char* kATHelpStr =
        "AT+CONTACT_TEST=<count [0-16]>[,<source [CUSTOM]>[,<seconds [1-600]>[,<outputs [LOCAL FEEDS ALL]>]]]\r\n\t"
        "Simulate aircraft that circle the receiver position (AT+RX_POSITION), to test outputs and servers. Default: "
        "CUSTOM, 60 s, LOCAL. 0 stops and removes them. Never saved.\r\n\t"
        "They have the non-ICAO addresses FFFF00 to FFFF0F and are marked as a test: CSBee #X FLAGS bit 10, Aircraft "
        "JSON \"test\":true, MAVLink SIMULATED flag, ASTERIX SIM bit, callsign TEST01 to TEST16.\r\n\t"
        "LOCAL: CSBee, Aircraft JSON and web map. FEEDS: also CSBee and Aircraft JSON network feeds. ALL: also MAVLink "
        "and ASTERIX, and GDL90 except on network feeds. FLARM NMEA never carries them.\r\n\t"
        "ALL needs a fixed receiver position (AT+RX_POSITION=FIXED). It works like FEEDS while the position has "
        "another source.\r\n\t"
        "AT+CONTACT_TEST?\r\n\tCONTACT_TEST=<count>,<source>,<seconds left>,<outputs>";

    struct Config {
        uint8_t count = 0;  // 0 stops the test.
        SubGHzContact::Source source = SubGHzContact::kSourceCustom;
        uint16_t duration_s = kDefaultDurationS;
        Outputs outputs = kOutputsLocal;
    };

    /**
     * Parses <count>[,<source>[,<seconds>[,<outputs>]]]. Empty arguments take their defaults.
     * @retval nullptr if the arguments are valid, otherwise the error message.
     */
    static const char* ParseArgs(const std::string_view args[], uint16_t num_args, Config& config);

    /**
     * Whether a test can start at the receiver position (either product's RxPosition).
     * @retval nullptr if it can, otherwise the error message.
     */
    template <typename RxPositionT>
    static const char* CheckPosition(const Config& config, const RxPositionT& rx_position, bool rx_position_available) {
        if (config.outputs == kOutputsAll && !IsFixedPosition(rx_position)) {
            return "ALL needs a fixed receiver position (AT+RX_POSITION=FIXED,<lat_deg>,<lon_deg>). Use LOCAL or FEEDS.";
        }
        if (!rx_position_available) {
            return "No receiver position to circle. Set one, e.g. AT+RX_POSITION=FIXED,<lat_deg>,<lon_deg>.";
        }
        return nullptr;
    }

    /**
     * Starts a test, or replaces the running one.
     * @param[in] center Center of the circles.
     * @param[in] center_altitude_m Altitude of the center.
     */
    void Start(const Config& config, const GeoReference& center, int32_t center_altitude_m, uint32_t now_ms);
    void Stop() { config_.count = 0; }

    /**
     * The next contact that is due. Call it on every main loop pass. After the test it removes the aircraft.
     * @param[in] position_is_fixed IsFixedPosition() of the receiver position. Without it a test of all outputs keeps to
     * those that mark test contacts for every reader.
     * @param[out] packet The contact, to be ingested like a received packet.
     * @retval False if none is due.
     */
    bool Next(uint32_t now_ms, bool position_is_fixed, RawSubGHzPacket& packet);

    // Whether the user entered the receiver position (either product's RxPosition). With any other source the receiver
    // may be in an aircraft, whose pilot or autopilot must not get test contacts.
    template <typename RxPositionT>
    static bool IsFixedPosition(const RxPositionT& rx_position) {
        return rx_position.source == RxPositionT::kPositionSourceFixed;
    }

    // Altitude for Start() from RxPosition::gnss_altitude_ft, a sentinel if the aircraft it follows has none.
    static int32_t CenterAltitudeM(int32_t gnss_altitude_ft) {
        return gnss_altitude_ft >= -2000 && gnss_altitude_ft <= 60000 ? FeetToMetersRounded(gnss_altitude_ft) : 0;
    }

    bool IsRunning() const { return config_.count > 0; }
    // True while there are aircraft to send or to remove.
    bool IsActive() const { return IsRunning() || num_shown_ > 0; }
    const Config& config() const { return config_; }
    uint16_t RemainingS(uint32_t now_ms) const;

   private:
    SubGHzContact MakeContact(uint8_t index, uint32_t now_ms) const;

    Config config_;
    GeoReference center_;
    int32_t center_altitude_m_ = 0;
    uint32_t start_ms_ = 0;
    uint32_t round_ms_ = 0;    // Start of the round of reports in progress.
    uint8_t next_index_ = 0;   // Next aircraft of the round.
    uint8_t num_shown_ = 0;    // Aircraft sent and not removed yet: indices 0 to num_shown_ - 1.
};
