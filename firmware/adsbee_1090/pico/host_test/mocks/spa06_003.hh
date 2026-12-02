#pragma once

// Host-test stand-in for the ADSBee Winglet barometer driver (esp/main/winglet/peripherals/spa06_003.hh), which needs
// ESP-IDF; winglet_gdl90.cpp only uses these two calls.
class Spl06003 {
   public:
    bool IsInitialized() const { return initialized; }
    float GetAltitudeMeters() const { return altitude_m; }

    bool initialized = false;
    float altitude_m = 0.f;
};
