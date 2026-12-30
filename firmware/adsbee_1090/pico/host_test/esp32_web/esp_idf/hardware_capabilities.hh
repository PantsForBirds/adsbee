#pragma once

#include <cstdint>

class HardwareCapabilities {
   public:
    static uint32_t GetInternalFreeBytes() { return 100 * 1024; }
};
