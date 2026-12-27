#pragma once

#include "aircraft_dictionary.hh"
#include "settings.hh"
#include "stdint.h"

// mavlink.h keeps the version, sequence number and signing state of each channel in an array, of 4 by default, and
// doesn't check the index. CommsManager::ReportMAVLINK() uses the report sink as the channel: a feed slot on the ESP32,
// a serial interface elsewhere.
#if defined(ON_PICO) || defined(ON_TI)
#define MAVLINK_COMM_NUM_BUFFERS SettingsManager::kNumSerialInterfaces
#else
#define MAVLINK_COMM_NUM_BUFFERS SettingsManager::Settings::kMaxNumFeeds
#endif
#include "mavlink.h"

// HEARTBEAT.mavlink_version: always 3 for both MAVLink 1 and 2 (the start byte carries the framing version).
static constexpr uint8_t kMAVLINKHeartbeatMavlinkVersion = 3;

/**
 * HEARTBEAT sent at the start of each MAVLink reporting round: an active ADS-B receiver.
 */
mavlink_heartbeat_t MAVLINKHeartbeatMessage();

uint8_t AircraftCategoryToMAVLINKEmitterType(ADSBTypes::EmitterCategory emitter_category);

mavlink_adsb_vehicle_t ModeSAircraftToMAVLINKADSBVehicleMessage(const ModeSAircraft &aircraft);
mavlink_adsb_vehicle_t UATAircraftToMAVLINKADSBVehicleMessage(const UATAircraft &aircraft);
mavlink_adsb_vehicle_t GeometricAircraftToMAVLINKADSBVehicleMessage(const GeometricAircraft &aircraft);
mavlink_adsb_vehicle_t RemoteIDAircraftToMAVLINKADSBVehicleMessage(const RemoteIDAircraft &aircraft);
