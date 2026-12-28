#pragma once

#include "aircraft_dictionary.hh"
#include "settings.hh"

struct ADSBee {
    AircraftDictionary aircraft_dictionary;
    bool rx_position_available = false;
    SettingsManager::RxPosition rx_position;
};
extern ADSBee adsbee;
