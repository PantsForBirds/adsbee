#!/usr/bin/env python3
"""Side-by-side PNG of a parity result: firmware | simulator | difference (red), 3x.
   python3 tools/parity/to_png.py <out dir> <state id> [png]"""
import sys
import numpy as np
from PIL import Image

def rd(p):
    b = open(p, "rb").read()
    hdr = b"P4\n264 176\n"
    return np.unpackbits(np.frombuffer(b[len(hdr):], np.uint8).reshape(176, 33), axis=1)[:, :264]

out, sid = sys.argv[1], sys.argv[2]
a, e, d = (rd(f"{out}/{sid}.{k}.pbm") for k in ("actual", "expected", "diff"))
gap = np.full((176, 4), 3, np.uint8)
img = np.hstack([a, gap, e, gap, np.where(d > 0, 2, a)])
pal = np.array([[226, 223, 212], [28, 28, 26], [220, 40, 40], [140, 140, 140]], np.uint8)
Image.fromarray(pal[img]).resize((img.shape[1] * 3, img.shape[0] * 3), Image.NEAREST).save(sys.argv[3] if len(sys.argv) > 3 else f"{out}/{sid}.png")
