#pragma once

#include <stdint.h>

#include "gdl90/gdl90_utils.hh"

class SensorFusion;
class Spl06003;

// ADSBee Winglet additions to the GDL90 output: AHRS attitude messages and the barometric ownship altitude. Called from
// ADSBeeServer only if BoardIdentity::IsWinglet(). (The ForeFlight ID message is sent for every board by ADSBeeServer.)
namespace WingletGDL90 {

static constexpr uint32_t kAHRSReportingIntervalMs = 200;  // 5 Hz.
static constexpr uint16_t kNumMessages = 2;                // Stratux AHRS, ForeFlight AHRS.

// Sources for the messages; null until WingletApp::Init() sets them (no messages, no altitude).
void SetSources(SensorFusion* fusion, Spl06003* barometer);

// Puts the barometric pressure altitude into the ownship report, which main's report leaves invalid for a GNSS fix.
void SetOwnshipPressureAltitude(GDL90Reporter::GDL90TargetReportData& ownship_data);

/**
 * Writes the next Winglet message due at timestamp_ms: the Stratux 0x4C and ForeFlight 0x65 AHRS messages at 5 Hz.
 * Call with index 0 .. kNumMessages - 1 in order, every main loop.
 * @retval Number of bytes written to buf, 0 if that message is not due.
 */
uint16_t WriteMessage(GDL90Reporter& gdl90, uint32_t timestamp_ms, uint16_t index, uint8_t* buf, uint16_t buf_len);

}  // namespace WingletGDL90
