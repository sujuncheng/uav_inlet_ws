#!/usr/bin/env python3
"""Generate mathematically exact, scannable V1-H symbols and a metric A4 cut set."""
import argparse
from importlib.util import find_spec
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
TEST_DEPS = Path.home() / ".cache/uav_inlet_ws/test-deps"
# Optional local dependencies for this printing tool only. Prefer the system packages.
if find_spec("reportlab") is None and (TEST_DEPS / "python/reportlab").is_dir():
    sys.path.append(str(TEST_DEPS / "python"))

import cv2
import numpy as np
import pyqrcode
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas

VISION = ROOT / "src/inlet_vision"
sys.path.insert(0, str(VISION / "src"))
from inlet_vision.board import Board, DIRECTIONS, MODULES, QUIET  # noqa: E402
from inlet_vision.config_paths import config_path  # noqa: E402
from inlet_vision.decode import detect  # noqa: E402

INK, MUTED, TEAL, LIGHT = "#102D3C", "#425E6B", "#006F69", "#D0DFE1"
WORDS = {"U": "前左", "D": "后右", "L": "后左", "R": "前右"}


def font_path():
    wqy = "usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"
    for path in (os.getenv("INLET_FONT"), Path("/") / wqy, TEST_DEPS / wqy):
        if path and Path(path).is_file():
            return str(path)
    return None


def rows(matrix):
    """Coalesce adjacent modules into vector rectangles."""
    for y, row in enumerate(matrix):
        start = None
        for x, black in enumerate([*row, 0]):
            if black and start is None:
                start = x
            elif not black and start is not None:
                yield start, y, x - start
                start = None


def export(board, folder):
    folder.mkdir(parents=True, exist_ok=True)
    matrices = {}
    for d in DIRECTIONS:
        payload = board.payload(d)
        code = pyqrcode.create(payload, version=1, error="H", mode="alphanumeric")
        matrix = np.pad(np.array(code.code, dtype=np.uint8), QUIET)
        n = MODULES + 2 * QUIET
        assert matrix.shape == (n, n)
        img = np.kron(255 * (1 - matrix), np.ones((20, 20), np.uint8))
        if [v for v, _ in detect(img)] != [payload]:
            raise ValueError("decoder check failed: " + payload)
        if not cv2.imwrite(str(folder / (d + ".png")), img):
            raise OSError("PNG export failed")
        side = board.paper_m * 1000
        path = "".join("M%d %dh%dv1H%dz" % (x, y, w, x) for x, y, w in rows(matrix))
        svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{side:g}mm" height="{side:g}mm" '
               f'viewBox="0 0 {n} {n}" shape-rendering="crispEdges">\n'
               f'<title>{payload}</title><rect width="{n}" height="{n}" fill="white"/>\n'
               f'<path d="{path}"/>\n</svg>\n')
        (folder / (d + ".svg")).write_text(svg, encoding="utf-8")
        matrices[d] = matrix
    return matrices


def make_pdf(board, matrices, output, font):
    side = board.paper_m * 1000
    if side > 180:
        raise ValueError("Labels wider than 180 mm need a larger sheet. Use actual-size SVGs.")
    pdfmetrics.registerFont(TTFont("CN", font))
    output.parent.mkdir(parents=True, exist_ok=True)
    c = Canvas(str(output), pagesize=A4, pageCompression=1, invariant=1)
    c.setTitle("进料口四码定位 | " + board.station)
    c.setAuthor("uav_inlet_ws")

    def text(x, y, s, pt=11, color=INK, face="CN", align="left"):
        c.setFont(face, pt)
        c.setFillColor(HexColor(color))
        draw = {"left": c.drawString, "center": c.drawCentredString, "right": c.drawRightString}[align]
        draw(x * mm, (297 - y) * mm, s)

    def line(x, y, u, v, color=LIGHT, weight=0.35):
        c.setStrokeColor(HexColor(color))
        c.setLineWidth(weight * mm)
        c.line(x * mm, (297-y) * mm, u * mm, (297-v) * mm)

    def frame(page):
        text(15, 16, board.station + "    /    INLET", 11, TEAL, "Helvetica-Bold")
        text(195, 16, "%02d   /   05" % page, 10, MUTED, "Helvetica", "right")
        line(15, 21, 195, 21)
        line(15, 272, 195, 272)
        text(15, 282, "A4  ·  实际大小 100%  ·  关闭适应纸张", 10, MUTED)
        line(145, 280, 195, 280, INK, 0.3)
        for x in (145, 195):
            line(x, 278, x, 282, INK, 0.3)
        text(170, 277, "50 mm", 9, INK, "Helvetica", "center")

    def draw_code(x, y, size, matrix):
        step = size * mm / len(matrix)
        c.setFillColorRGB(1, 1, 1)
        c.rect(x * mm, (297-y-size) * mm, size * mm, size * mm, stroke=0, fill=1)
        c.setFillColorRGB(0, 0, 0)
        p = c.beginPath()
        for u, v, w in rows(matrix):
            p.rect(x*mm + u*step, (297-y)*mm - (v+1)*step, w*step, step)
        c.drawPath(p, stroke=0, fill=1)

    def dimension(value):
        # Round only the captions. The vector paths keep the exact module pitch.
        return f"{value:.2f}".rstrip("0").rstrip(".")

    frame(1)
    text(15, 35, "四角码贴安装图", 24)
    text(15, 45, "俯视示意    /    台面 675 × 675 mm    /    仅剪贴第 2 至 5 页", 11, MUTED)
    rate = 118 / .675
    small = rate * board.paper_m
    c.setStrokeColor(HexColor(MUTED))
    c.setLineWidth(0.32*mm)
    c.rect(46*mm, (297-178)*mm, 118*mm, 118*mm, fill=0)
    text(105, 56, "机头朝前    +X", 11, TEAL, align="center")
    text(105, 184, "检修门侧", 11, TEAL, align="center")
    # Top-view rails and parked bars, in the same FLU frame as Gazebo.
    def plan_line(x1, y1, x2, y2, color, width):
        line(105-y1*rate, 119-x1*rate, 105-y2*rate, 119-x2*rate, color, width*rate)

    for sign in (-1, 1):
        plan_line(sign*.125, .048, sign*.325, .048, LIGHT, .005)
        plan_line(.048, sign*.125, .048, sign*.325, LIGHT, .005)
        plan_line(sign*.201775, -.125, sign*.201775, .125, MUTED, .018)
        plan_line(-.125, sign*.252782, .125, sign*.252782, MUTED, .018)
    line(105, 78, 105, 65, TEAL, .6)
    for x in (102, 108):
        line(x, 69, 105, 65, TEAL, .6)
    for d, loc in board.centers.items():
        x, y = 105 - loc.imag*rate, 119 - loc.real*rate
        draw_code(x-small/2, y-small/2, small, matrices[d])
        c.setStrokeColor(HexColor(LIGHT))
        c.setLineWidth(0.25*mm)
        c.rect((x-small/2)*mm, (297-y-small/2)*mm, small*mm, small*mm, fill=0)
        text(31 if loc.imag > 0 else 179, y+1.5, d + "  " + WORDS[d], 12, TEAL, align="center")
    c.setFillColor(HexColor(INK))
    c.circle(105*mm, (297-119)*mm, .040*rate*mm, fill=1, stroke=0)
    text(105, 120.2, "进料口", 9, "#FFFFFF", align="center")
    line(15, 191, 195, 191)
    def pitch(component):
        v = {dimension(abs(component(c)) * 1000) for c in board.centers.values()}
        return next(iter(v)) + " mm" if len(v) == 1 else "见各页"
    for i, (label, value) in enumerate([
            ("码心距孔心 · 前后", pitch(lambda c: c.real)),
            ("码心距孔心 · 左右", pitch(lambda c: c.imag)),
            ("单张裁后边长", dimension(side) + " mm")]):
        x = 15 + i*62
        text(x, 200, label, 10, MUTED)
        text(x, 211, value, 17, TEAL, "Helvetica-Bold" if value.isascii() else "CN")
    text(15, 227, "01    量取页脚标尺。按四角裁切线剪下整张方贴，保留白边。", 11)
    text(15, 239, "02    移除旧码。机头背向检修门，指向 U 和 R 两码之间。四个码心与孔心共面。", 11)
    text(15, 251, "03    四张朝向一致。左上、右上、左下为定位方块，右下无定位方块。", 11)
    text(15, 263, "04    表面保持平整、哑光。检查推杆全行程与码贴、进料口均无干涉。", 11)
    c.showPage()

    for i, d in enumerate(DIRECTIONS, 2):
        frame(i)
        text(15, 36, d + "    " + WORDS[d], 23)
        text(195, 36, board.payload(d), 18, TEAL, "Helvetica-Bold", "right")
        pos = board.centers[d]
        dx = ("前" if pos.real > 0 else "后") + dimension(abs(pos.real)*1000)
        dy = ("左" if pos.imag > 0 else "右") + dimension(abs(pos.imag)*1000)
        text(15, 45, f"码心相对孔心    {dx} mm    {dy} mm    /    本页上边朝机头，背向检修门", 11, MUTED)
        x, y = (210-side)/2, 143-side/2
        draw_code(x, y, side, matrices[d])
        for u, sign_x in ((x, -1), (x+side, 1)):
            for v, sign_y in ((y, -1), (y+side, 1)):
                line(u+sign_x, v, u+5*sign_x, v, INK, 0.22)
                line(u, v+sign_y, u, v+5*sign_y, INK, 0.22)
            line(u+sign_x, 143, u+4*sign_x, 143, TEAL, 0.36)
        for v, sign in ((y, -1), (y+side, 1)):
            line(105, v+sign, 105, v+4*sign, TEAL, 0.36)
        symbol = 1000 * board.symbol_size_m
        text(15, 248, f"裁后 {dimension(side)} × {dimension(side)} mm    /    码体 {dimension(symbol)} mm"
             f"    /    单侧白边 {dimension((side-symbol)/2)} mm", 12)
        text(15, 259, "黑色短线为裁切参照，绿色短线对应码心。请保留完整白边。", 11, MUTED)
        c.showPage()
    c.save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", type=Path)
    parser.add_argument("--markers", type=Path, default=VISION / "markers")
    parser.add_argument("--pdf", type=Path, default=ROOT / "output/pdf/inlet_markers_A4.pdf")
    parser.add_argument("--font", default=font_path(), help="Path to a Chinese TrueType font")
    args = parser.parse_args()
    if not args.font:
        parser.error("Supply a Chinese TrueType font with --font")
    board = Board.load(config_path("board.yaml", explicit=args.board))
    make_pdf(board, export(board, args.markers), args.pdf, args.font)
    print("Wrote", args.markers, "and", args.pdf)
