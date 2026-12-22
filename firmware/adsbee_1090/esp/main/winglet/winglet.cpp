#include "winglet.hh"

#include "comms.hh"  // Logging.
#include "settings.hh"

bool Winglet::is_winglet_ = false;

bool Winglet::IsWinglet() {
    SettingsManager::DeviceInfo device_info;
    return SettingsManager::GetDeviceInfo(device_info) && device_info.PartCodeIsValid() &&
           device_info.GetPartNumber() == SettingsManager::DeviceInfo::kPNADSBeeWinglet;
}

void Winglet::Start() {
    is_winglet_ = IsWinglet();
    if (!is_winglet_) return;
    CONSOLE_INFO("Winglet::Start", "ADSBee Winglet.");
}

void Winglet::Update() {
    if (!is_winglet_) return;
}
