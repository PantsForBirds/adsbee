#pragma once
// Copied from winglet-ui-sim fonts/c (tools/fonts/ttf2epd.py, t-0466/t-0470); only the tables the firmware ships are declared.
#include <stdint.h>
// pFONT: proportional 1-bit font (proposed fonts.h extension; tools/fonts/README.md).
// Glyph g = c - first. Bitmap: widths[g] px x height rows, ceil(w/8) bytes/row MSB-first at data+offsets[g].
// Draw the bitmap at (pen_x + xo[g], y_top); advance pen by adv[g] (+ kern dx for the pair).
typedef struct { uint8_t left, right; int8_t dx; } pKernPair;   // sorted by (left, right)
typedef struct {
  const uint8_t *data; const uint16_t *offsets; const uint8_t *widths; const uint8_t *adv; const int8_t *xo;
  const pKernPair *kern; uint16_t num_kern;
  uint8_t first, count, height, ascent, cap_height, x_height;
} pFONT;
extern const pFONT spleen5_px;
extern const pFONT inter_S;
extern const pFONT inter_M;
extern const pFONT inter_L;
