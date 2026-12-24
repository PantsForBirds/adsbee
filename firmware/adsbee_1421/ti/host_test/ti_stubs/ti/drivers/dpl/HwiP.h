#pragma once

// Host stub (test_lr2021_drain.cc implements it).

#include <cstdint>

uintptr_t HwiP_disable();
void HwiP_restore(uintptr_t key);
