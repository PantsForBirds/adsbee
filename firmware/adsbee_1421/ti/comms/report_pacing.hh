#pragma once

#include <stdint.h>

// How aircraft reports share the console's TX ring, shared with the host tests.
namespace ReportPacing {

static constexpr uint16_t kTxRingBytes = 8192;
// Reports are added while no more than this is queued. The line stays busy between main loop passes, and most of the ring
// stays free, so console answers find room and come soon.
static constexpr uint16_t kMaxQueuedTxBytes = kTxRingBytes / 4;

constexpr bool HasRoom(uint16_t queued_bytes) { return queued_bytes <= kMaxQueuedTxBytes; }

}  // namespace ReportPacing
