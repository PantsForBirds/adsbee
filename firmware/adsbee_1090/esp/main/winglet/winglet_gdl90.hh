#pragma once

#include <stdint.h>

#include "gdl90/gdl90_utils.hh"

class AHRSSource;
class Spl06003;

// ADSBee Winglet additions to the GDL90 output: AHRS attitude messages and the barometric ownship altitude, for an
// ADSBee Winglet only. (The ForeFlight ID message is sent for every board by ADSBeeServer.)
namespace WingletGDL90 {

static constexpr uint32_t kAHRSReportingIntervalMs = 200;  // 5 Hz.
static constexpr uint16_t kNumMessages = 2;                // Stratux AHRS, ForeFlight AHRS.
// Largest framed message: the 24-byte Stratux AHRS message and its CRC, every byte escaped, plus 2 flag bytes = 54.
static constexpr uint16_t kMaxMessageLenBytes = 64;

// Sources for the messages; null until WingletApp::Init() sets them (no messages, no altitude).
void SetSources(const AHRSSource* ahrs, Spl06003* barometer);

// Puts the barometric pressure altitude into the ownship report, which main's report leaves invalid for a GNSS fix.
void SetOwnshipPressureAltitude(GDL90Reporter::GDL90TargetReportData& ownship_data);

// Sends a framed GDL90 message to the WiFi and BLE GDL90 clients.
using SendFn = void (*)(const uint8_t* buf, uint16_t len);

/**
 * Sends the AHRS messages due at timestamp_ms with send(), on an ADSBee Winglet whose GDL90 output is on (WiFi or BLE
 * clients). The one gate for these messages; call every main loop.
 */
void Report(GDL90Reporter& gdl90, uint32_t timestamp_ms, bool gdl90_output_on, SendFn send);

/**
 * Writes the next Winglet message due at timestamp_ms: the Stratux 0x4C and ForeFlight 0x65 AHRS messages at 5 Hz.
 * Called by Report() with index 0 .. kNumMessages - 1 in order.
 * @retval Number of bytes written to buf, 0 if that message is not due or the attitude source is not valid.
 */
uint16_t WriteMessage(GDL90Reporter& gdl90, uint32_t timestamp_ms, uint16_t index, uint8_t* buf, uint16_t buf_len);

}  // namespace WingletGDL90
