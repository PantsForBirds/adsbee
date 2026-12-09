#pragma once

// MLAT: one-shot timer (GPT1B, 48 MHz) that sends a held sweep's level request when its young sync edge has aged
// (LR2021::StartRxDrainAt, LR2021::HoldLevelRequest), instead of the main loop waiting in place.

#include <cstdint>

namespace mlat_sweep_timer {

// fxn runs in a HWI at the GPIO HWIs' priority (the lowest), so it never interleaves with the LR2021 drain chain.
void Start(void (*fxn)());
void Stop();
// Calls fxn once, ticks (48 MHz, 1 to 65535) from now. Replaces a pending shot.
void Fire(uint32_t ticks);

static constexpr uint32_t kMaxTicks = 0xFFFF;

}  // namespace mlat_sweep_timer
