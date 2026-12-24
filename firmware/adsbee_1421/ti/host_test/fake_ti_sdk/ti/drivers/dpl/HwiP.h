#pragma once

// The part of the TI driver porting layer that lr2021/ uses, for host tests, which have no interrupts.

#include <cstdint>

inline uintptr_t HwiP_disable() { return 0; }
inline void HwiP_restore(uintptr_t) {}
