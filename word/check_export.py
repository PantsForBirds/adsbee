#!/usr/bin/env python3
"""Check that a PDF exported from a docx has all of its pictures and words.

LibreOffice leaves out what it can't draw and reports no error: the pinouts of the 1421 Devkit datasheet, EMF pictures pasted
from Affinity in Word on a Mac, were missing from its PDF for ten weeks.

    pip install pymupdf
    word/check_export.py word/exports word/datasheet_adsbee_m1421.docx ...     # the folder with the PDFs, then the docx files

Pictures: each one in the docx's body needs one of its size in the PDF, and that place can't be blank. One in a group
can have any size there; one that is hidden in Word doesn't count. Words: each word of three letters or more in the body
(tables and text boxes too) has to be somewhere in the PDF.
"""
import math
import re
import sys
import unicodedata
import zipfile
from pathlib import Path
from xml.etree import ElementTree

import pymupdf

W = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"
WP = "{http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing}"
A = "{http://schemas.openxmlformats.org/drawingml/2006/main}"
R = "{http://schemas.openxmlformats.org/officeDocument/2006/relationships}"
MC = "{http://schemas.openxmlformats.org/markup-compatibility/2006}"
EMU_PER_PT = 12700
SLACK = 3  # points a picture may be larger or smaller in the PDF


def read_docx(path):
    """The pictures (name, width and height in points) and the words of a docx's body."""
    with zipfile.ZipFile(path) as z:
        body = ElementTree.fromstring(z.read("word/document.xml"))
        rels = ElementTree.fromstring(z.read("word/_rels/document.xml.rels"))
    target = {r.get("Id"): r.get("Target") for r in rels}
    for parent in list(body.iter()):  # the same thing once more, for old versions of Word
        for old in parent.findall(f"{MC}Fallback"):
            parent.remove(old)
    pictures = []
    for tag in ("inline", "anchor"):
        for drawing in body.iter(WP + tag):
            if drawing.find(f"{WP}docPr").get("hidden") in ("1", "true"):
                continue
            size = pdf_size(drawing)
            blips = list(drawing.iter(f"{A}blip"))
            for blip in blips:
                name = target.get(blip.get(f"{R}embed") or blip.get(f"{R}link"), "?")
                pictures.append((name, *(size if len(blips) == 1 else (None, None))))  # in a group: any size
    text = []
    for p in body.iter(f"{W}p"):
        text.append("".join(t.text or "" for t in p.iter(f"{W}t")))
    return pictures, words("\n".join(text))


def pdf_size(drawing):
    """Width and height of a drawing's picture in the PDF, in points: there it is whole, also what a crop hides, and may be turned."""
    extent = drawing.find(f"{WP}extent")
    crop, turn = drawing.find(f".//{A}srcRect"), drawing.find(f".//{A}xfrm")
    hidden = {k: int(crop.get(k, 0)) / 100000 if crop is not None else 0 for k in "ltrb"}
    width = int(extent.get("cx")) / EMU_PER_PT / (1 - hidden["l"] - hidden["r"])
    height = int(extent.get("cy")) / EMU_PER_PT / (1 - hidden["t"] - hidden["b"])
    angle = math.radians(int(turn.get("rot", 0)) / 60000 if turn is not None else 0)
    c, s = abs(math.cos(angle)), abs(math.sin(angle))
    return width * c + height * s, width * s + height * c


def words(text):
    text = unicodedata.normalize("NFKC", text)  # ligatures
    text = re.sub("[\u200b\u00ad\u2060]", "", text)  # marks for line breaks
    return set(re.findall(r"[^\W_]{3,}", text))


def is_blank(page, box):
    pixels = page.get_pixmap(clip=box, colorspace=pymupdf.csGRAY, alpha=False).samples
    return not pixels or max(pixels) - min(pixels) < 8


def check(docx, pdf):
    """What of the docx isn't in the PDF, in words."""
    pictures, wanted = read_docx(docx)
    found, text = [], []
    with pymupdf.open(pdf) as doc:
        for page in doc:
            text.append(page.get_text())
            for image in page.get_image_info():
                box = pymupdf.Rect(image["bbox"])
                found.append((page.number + 1, box.width, box.height, is_blank(page, box & page.rect)))
    problems = []
    for name, width, height in sorted(pictures, key=lambda p: p[1] is None):  # those of any size last
        near = [f for f in found if width is None or (abs(f[1] - width) < SLACK and abs(f[2] - height) < SLACK)]
        best = min(near, key=lambda f: f[3], default=None)
        if best:
            found.remove(best)
        if not best or best[3]:
            hint = " (LibreOffice can't draw every EMF or WMF: put it in as a PNG)" if name.lower().endswith(("emf", "wmf")) else ""
            problems.append(f"picture {Path(name).name} is {'blank' if best else 'missing'}{hint}")
    # Words can be broken over two lines or run together in the PDF: look for them without anything between the letters.
    letters = re.sub(r"[\W_]+", "", unicodedata.normalize("NFKC", "".join(text)))
    lost = sorted(w for w in wanted if w not in letters)
    if lost:
        problems.append(f"{len(lost)} words are missing: {' '.join(lost[:20])}")
    return len(pictures), len(wanted), problems


def main(argv):
    if len(argv) < 3:
        sys.exit(__doc__)
    bad = False
    for docx in map(Path, argv[2:]):
        pdf = Path(argv[1]) / f"{docx.stem}.pdf"
        n, m, problems = check(docx, pdf)
        print(f"{pdf}: {n} pictures and {m} words in the docx, " + ("all in the PDF" if not problems else "NOT all in the PDF"))
        for p in problems:
            print(f"::error file={docx}::{docx.name}: {p}")
        bad |= bool(problems)
    return bad


if __name__ == "__main__":
    sys.exit(main(sys.argv))
