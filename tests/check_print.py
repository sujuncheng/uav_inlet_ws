#!/usr/bin/env python3
"""Validate the delivered print file itself. Requires pdftoppm from poppler-utils."""
from pathlib import Path
from shutil import which
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT / "src/inlet_vision"
sys.path.insert(0, str(VISION / "src"))
from inlet_vision.board import Board, DIRECTIONS, MODULES, QUIET  # noqa: E402
from inlet_vision.config_paths import config_path  # noqa: E402
from inlet_vision.decode import detect  # noqa: E402


def validate(folder, board, dpi=150):
    pdf = ROOT / "output/pdf/inlet_markers_A4.pdf"
    exe = which("pdftoppm") or str(Path.home() / ".cache/uav_inlet_ws/test-deps/usr/bin/pdftoppm")
    if not Path(exe).is_file():
        raise SystemExit("请安装 poppler-utils，或参阅 docs/validation.md")
    subprocess.run([exe, "-gray", "-r", str(dpi), str(pdf), str(folder / "page")], check=True)
    pages = sorted(folder.glob("page-*.pgm"))
    if len(pages) != 5:
        raise ValueError("expected a guide and four print pages")
    mm = dpi / 25.4
    side = board.paper_m * 1000
    guide = cv2.imread(str(pages[0]), cv2.IMREAD_GRAYSCALE)
    if guide is None or max(abs(np.array(guide.shape) - mm*np.array([297, 210]))) > 1:
        raise ValueError("expected an A4 placement guide")
    for page, key in zip(pages[1:], DIRECTIONS):
        name = board.payload(key)
        image = cv2.imread(str(page), cv2.IMREAD_GRAYSCALE)
        if image is None or max(abs(np.array(image.shape) - mm*np.array([297, 210]))) > 1:
            raise ValueError("expected A4")
        found = detect(image)
        if [k for k, _ in found] != [name]:
            raise ValueError("incorrect payload " + name)
        polygon = found[0][1]
        sides = np.linalg.norm(polygon - np.roll(polygon, 1, axis=0), axis=1) / mm
        if len(sides) != 4 or np.max(np.abs(sides - 1000 * board.symbol_size_m)) > 0.7:
            raise ValueError("incorrect printed dimensions " + name)
        svg = ET.parse(str(VISION / "markers" / (key + ".svg"))).getroot()
        if any(svg.attrib[k] != f"{side:g}mm" for k in ("width", "height")):
            raise ValueError("SVG dimensions " + name)
        reference = cv2.imread(str(VISION / "markers" / (key + ".png")), cv2.IMREAD_GRAYSCALE)
        n = MODULES + 2*QUIET
        centers = (np.arange(n) + 0.5) / n
        pixels = ((centers - 0.5) * side)[None, :] + np.array([[105], [143]])
        u, v = np.floor(pixels * mm).astype(int)
        ix = (centers * len(reference)).astype(int)
        expected = reference[np.ix_(ix, ix)] > 127
        if not np.array_equal(image[np.ix_(v, u)] > 127, expected):
            raise ValueError("PDF and PNG differ " + name)
        # The 118 mm drawing represents a 675 mm deck. Read each module at
        # its intended corner on the guide, including rotation and white border.
        offset = board.centers[key]
        origin = np.array([[105], [119]]) - np.array([[offset.imag], [offset.real]]) * 118 / .675
        positions = origin + (centers - .5) * side * 118 / 675
        u, v = np.floor(positions * mm).astype(int)
        if not np.array_equal(guide[np.ix_(v, u)] > 127, expected):
            raise ValueError("incorrect guide position or orientation " + name)
        print("%s  %s  %.3f mm  %d modules including quiet zone" %
              (page.stem, name, sides.mean(), n))


if __name__ == "__main__":
    with TemporaryDirectory() as folder:
        validate(Path(folder), Board.load(config_path("board.yaml")))
