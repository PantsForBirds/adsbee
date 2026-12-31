#pragma once

#include <cstdlib>

#define MALLOC_CAP_DMA 0
inline void* heap_caps_malloc(size_t len, int) { return malloc(len); }
inline void heap_caps_free(void* p) { free(p); }
