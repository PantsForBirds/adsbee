#include "contact_test.hh"

#include "adsb_types.hh"
#include "macros.hh"

namespace {
// Circles: each aircraft flies farther out, higher and faster than the one before, every other one counterclockwise.
constexpr int32_t kRadiusM = 2000, kRadiusStepM = 500;
constexpr int32_t kSpeedMps = 30, kSpeedStepMps = 5;
constexpr int32_t kHeightM = 300, kHeightStepM = 150;
constexpr int32_t kHeightSwingM = 100;  // Climbs and descends this much once per circle.
constexpr uint32_t kQuarterTurnAWB = 1u << 30;

constexpr uint8_t kCategories[] = {ADSBTypes::kEmitterCategoryLight, ADSBTypes::kEmitterCategoryGliderSailplane,
                                   ADSBTypes::kEmitterCategoryRotorcraft,
                                   ADSBTypes::kEmitterCategoryUltralightHangGliderParaglider};

bool ParseNumber(std::string_view arg, uint32_t max, uint32_t& value) {
    if (arg.empty() || arg.size() > 5) return false;
    value = 0;
    for (char c : arg) {
        if (c < '0' || c > '9') return false;
        value = value * 10 + (c - '0');
    }
    return value <= max;
}

int32_t MulQ30(int64_t value, int32_t q30) { return static_cast<int32_t>((value * q30) >> 30); }
}  // namespace

const char* ContactTest::ParseArgs(const std::string_view args[], uint16_t num_args, Config& config) {
    auto has_arg = [&](uint16_t i) { return num_args > i && !args[i].empty(); };
    config = Config();
    uint32_t value;
    static_assert(SubGHzContact::kMaxTestContacts == 16 && kMaxDurationS == 600, "Update the messages.");
    if (!has_arg(0) || !ParseNumber(args[0], SubGHzContact::kMaxTestContacts, value)) return "Count must be 0 to 16.";
    config.count = value;
    if (has_arg(1)) {
        uint8_t source = 0;
        while (source < SubGHzContact::kNumSources && args[1] != kSubGHzContactSources[source].at_name) source++;
        if (source == SubGHzContact::kNumSources) return "Source must be CUSTOM.";
        config.source = static_cast<SubGHzContact::Source>(source);
    }
    if (has_arg(2)) {
        if (!ParseNumber(args[2], kMaxDurationS, value) || value == 0) return "Seconds must be 1 to 600.";
        config.duration_s = value;
    }
    if (has_arg(3)) {
        uint8_t outputs = 0;
        while (outputs < kNumOutputs && args[3] != kOutputsStrs[outputs]) outputs++;
        if (outputs == kNumOutputs) return "Outputs must be LOCAL, FEEDS or ALL.";
        config.outputs = static_cast<Outputs>(outputs);
    }
    return nullptr;
}

void ContactTest::Start(const Config& config, const GeoReference& center, int32_t center_altitude_m, uint32_t now_ms) {
    config_ = config;
    center_ = center;
    center_altitude_m_ = center_altitude_m;
    start_ms_ = now_ms;
    round_ms_ = now_ms;
    next_index_ = 0;
}

uint16_t ContactTest::RemainingS(uint32_t now_ms) const {
    const uint32_t elapsed_s = (now_ms - start_ms_) / 1000;
    return IsRunning() && elapsed_s < config_.duration_s ? config_.duration_s - elapsed_s : 0;
}

SubGHzContact ContactTest::MakeContact(uint8_t index, uint32_t now_ms) const {
    const int32_t radius_m = kRadiusM + index * kRadiusStepM;
    const int32_t speed_mps = kSpeedMps + index * kSpeedStepMps;
    const bool clockwise = index % 2 == 0;

    // Bearing from the center. 683565276 = 2^32 / (2 * pi), the AWB of one radian.
    const uint32_t turned = static_cast<uint32_t>(static_cast<uint64_t>(speed_mps) * (now_ms - start_ms_) * 683565276u /
                                                  (static_cast<uint32_t>(radius_m) * 1000u));
    const uint32_t bearing = index * (UINT32_MAX / SubGHzContact::kMaxTestContacts) + (clockwise ? turned : -turned);
    const uint32_t track = bearing + (clockwise ? kQuarterTurnAWB : -kQuarterTurnAWB);
    int32_t sin_q30, cos_q30;
    SinCosQ30(bearing, sin_q30, cos_q30);

    // 11.132 mm per 1e-7 degrees of latitude. Longitude degrees shrink with the cosine of the latitude.
    const int32_t north_e7 = MulQ30(radius_m * 1000, cos_q30) * int64_t{1000} / 11132;
    const int32_t east_e7 = MulQ30(radius_m * 1000, sin_q30) * int64_t{1000} / 11132;
    const int32_t cos_lat_q30 = MAX(center_.cos_lat_q30, 1 << 24);  // Next to a pole.
    int64_t longitude_e7 = AWBToDegE7(center_.lon_awb) + (static_cast<int64_t>(east_e7) << 30) / cos_lat_q30;
    if (longitude_e7 > 1800000000) longitude_e7 -= 3600000000;
    if (longitude_e7 < -1800000000) longitude_e7 += 3600000000;

    SubGHzContact contact;
    contact.address = SubGHzContact::kTestAddressBase + index;
    contact.address_type = SubGHzContact::kAddressTest;
    contact.source = config_.source;
    contact.flags = SubGHzContact::kTest | SubGHzContact::kPositionValid | SubGHzContact::kAltitudeValid |
                    SubGHzContact::kTrackValid | SubGHzContact::kSpeedValid | SubGHzContact::kClimbValid;
    contact.latitude_e7 = Clamp(AWBToDegE7(center_.lat_awb) + north_e7, -900000000, 900000000);
    contact.longitude_e7 = static_cast<int32_t>(longitude_e7);
    contact.altitude_m =
        center_altitude_m_ + kHeightM + index * kHeightStepM + MulQ30(kHeightSwingM, sin_q30);
    contact.track_cdeg = static_cast<uint16_t>((static_cast<uint64_t>(track) * 36000) >> 32);
    contact.speed_cmps = speed_mps * 100;
    contact.climb_cmps = MulQ30(kHeightSwingM * 100 * speed_mps / radius_m, clockwise ? cos_q30 : -cos_q30);
    contact.emitter_category = kCategories[index % sizeof(kCategories)];
    contact.horizontal_accuracy_m = 10;
    return contact;
}

bool ContactTest::Next(uint32_t now_ms, int32_t ownship_speed_kts, RawSubGHzPacket& packet) {
    static constexpr int16_t kSignalStrengthDbm = -60;
    if (IsRunning() && RemainingS(now_ms) == 0) Stop();

    if (num_shown_ > config_.count) {
        num_shown_--;
        SubGHzContact contact;
        contact.address = SubGHzContact::kTestAddressBase + num_shown_;
        contact.address_type = SubGHzContact::kAddressTest;
        contact.flags = SubGHzContact::kTest | SubGHzContact::kTestRemove;
        packet = contact.ToPacket(kSignalStrengthDbm);
        return true;
    }
    if (!IsRunning()) return false;

    if (next_index_ >= config_.count) {
        if (now_ms - round_ms_ < kReportIntervalMs) return false;
        round_ms_ += kReportIntervalMs;
        if (now_ms - round_ms_ >= kReportIntervalMs) round_ms_ = now_ms;  // Fell behind.
        next_index_ = 0;
    }
    SubGHzContact contact = MakeContact(next_index_, now_ms);
    if (config_.outputs == kOutputsLocal) contact.flags |= SubGHzContact::kLocalOnly;
    if (config_.outputs == kOutputsAll && ownship_speed_kts <= kAirborneSpeedKts) {
        contact.flags |= SubGHzContact::kTestAllOutputs;
    }
    packet = contact.ToPacket(kSignalStrengthDbm);
    next_index_++;
    if (num_shown_ < next_index_) num_shown_ = next_index_;
    return true;
}
