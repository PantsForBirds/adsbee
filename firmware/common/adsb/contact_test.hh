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
    // Above this speed ownship counts as airborne, and the outputs a pilot or autopilot acts on get no test contacts.
    static constexpr int32_t kAirborneSpeedKts = 30;

    enum Outputs : uint8_t {
        kOutputsLocal = 0,  // CSBee, aircraft JSON and web map, on the device itself.
        kOutputsFeeds,      // Those on network feeds, too.
        kOutputsAll,        // Those, and GDL90, FLARM NMEA, MAVLink and ASTERIX (never GDL90 on network feeds).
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
        "and ASTERIX, and GDL90 and FLARM NMEA except on network feeds; none of these four while ownship is faster than "
        "30 kt.\r\n\t"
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
     * Starts a test, or replaces the running one.
     * @param[in] center Center of the circles.
     * @param[in] center_altitude_m Altitude of the center.
     */
    void Start(const Config& config, const GeoReference& center, int32_t center_altitude_m, uint32_t now_ms);
    void Stop() { config_.count = 0; }

    /**
     * The next contact that is due. Call it on every main loop pass. After the test it removes the aircraft.
     * @param[in] ownship_speed_kts Speed of the aircraft that carries the receiver, 0 if unknown.
     * @param[out] packet The contact, to be ingested like a received packet.
     * @retval False if none is due.
     */
    bool Next(uint32_t now_ms, int32_t ownship_speed_kts, RawSubGHzPacket& packet);

    // Speed of ownship from the receiver position (either product's RxPosition); 0 if it isn't ownship's position.
    template <typename RxPositionT>
    static int32_t OwnshipSpeedKts(const RxPositionT& rx_position, bool rx_position_available) {
        return rx_position_available && (rx_position.source == RxPositionT::kPositionSourceGNSS ||
                                         rx_position.source == RxPositionT::kPositionSourceAircraftMatchingICAO)
                   ? rx_position.speed_kts
                   : 0;
    }

    // Altitude for Start() from RxPosition::gnss_altitude_ft, which holds a sentinel if the aircraft it follows has none.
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
