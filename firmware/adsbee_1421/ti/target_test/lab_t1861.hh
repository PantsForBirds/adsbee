#pragma once
// BENCH ONLY (t-1861): AT+LRX, compiled in with -DLAB_T1861. See lab_t1861.cpp.
#ifdef LAB_T1861
#include "cpp_at.hh"

CPP_AT_CALLBACK(ATLabT1861Callback);
// Call once per main loop pass: runs the gain alternation of AT+LRX=T.
void LabT1861Update();
#endif
