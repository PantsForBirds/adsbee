#pragma once

#include "gnss/gnss_fix.hh"

struct GNSSReceiver {
    GNSSFix Snapshot(uint32_t) const { return GNSSFix(); }
};
inline GNSSReceiver gnss_receiver;
