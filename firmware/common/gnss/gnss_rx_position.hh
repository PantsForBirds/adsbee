#pragma once

#include "gnss/gnss_fix.hh"

/**
 * Receiver position from a GNSS fix (AT+RX_POSITION=GNSS). Leaves baro_altitude_ft alone: GNSS has no pressure
 * altitude.
 * @param[in] fix GNSSFix snapshot.
 * @param[out] rx_position SettingsManager::RxPosition of either product; untouched without a valid position.
 * @retval True if the fix has a valid position.
 */
template <typename RxPosition>
bool RxPositionFromGNSSFix(const GNSSFix& fix, RxPosition& rx_position) {
    if (!fix.position_valid) return false;
    rx_position.latitude_awb = fix.latitude_awb;
    rx_position.longitude_awb = fix.longitude_awb;
    rx_position.gnss_altitude_ft = fix.altitude_msl_ft;
    rx_position.heading_deg = fix.heading_deg;
    rx_position.speed_kts = fix.speed_kts;
    return true;
}
