"""pack_web.py SRC OUT: gzip a web file for the ESP32 to serve as is.

An .html file first gets its local stylesheets and scripts inlined, so the page loads in one request.
"""
import re
import struct
import sys
import zlib
from pathlib import Path


def inline(html, folder):
    def replace(match):
        tag, name = ("style", match[1]) if match[1] else ("script", match[2])
        text = (folder / name).read_text(encoding="utf-8")
        # Either would end the inlined element early or change how the browser reads it.
        if re.search("</%s|<!--" % tag, text, re.IGNORECASE):
            sys.exit("%s: cannot inline text containing </%s or <!--" % (name, tag))
        return "<%s>\n%s</%s>" % (tag, text, tag)

    # Only tags written exactly like this are inlined. A URL with a scheme (https:) is left alone.
    return re.sub(r'<link rel="stylesheet" href="([^":]+)">|<script src="([^":]+)"></script>', replace, html)


def gzip(data):
    # A fixed header (no file name or time) keeps builds reproducible.
    deflate = zlib.compressobj(9, zlib.DEFLATED, -15)
    return (b"\x1f\x8b\x08\x00\x00\x00\x00\x00\x02\xff" + deflate.compress(data) + deflate.flush() +
            struct.pack("<II", zlib.crc32(data), len(data) & 0xFFFFFFFF))


if __name__ == "__main__":
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    data = src.read_bytes()
    if src.suffix == ".html":
        data = inline(data.decode("utf-8"), src.parent).encode("utf-8")
    out.write_bytes(gzip(data))
