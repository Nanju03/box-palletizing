"""Generate the vector A4 ChArUco insert for the NERO G2 carrier."""

import math
from pathlib import Path

import cairo
import cv2


OUTPUT = Path(__file__).with_name("charuco_25mm_a4_cutline.pdf")
PT_PER_MM = 72 / 25.4
PAGE_WIDTH, PAGE_HEIGHT = 297.0, 210.0
CARRIER_WIDTH, CARRIER_HEIGHT, CORNER_RADIUS = 220.0, 170.0, 3.0
COLUMNS, ROWS, PITCH = 8, 6, 25.0
MARKER_SIDE, MARKER_MODULES = 17.5, 6


def draw_board(ctx):
    """Match the 4.5.4 layout: white above left, then marker IDs in reading order."""
    board_x = (PAGE_WIDTH - COLUMNS * PITCH) / 2
    board_y = (PAGE_HEIGHT - ROWS * PITCH) / 2
    inset = (PITCH - MARKER_SIDE) / 2
    module = MARKER_SIDE / MARKER_MODULES
    marker_id = 0
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    for row in range(ROWS):
        for column in range(COLUMNS):
            x = board_x + column * PITCH
            y = board_y + row * PITCH
            if (row + column) % 2:
                ctx.rectangle(x, y, PITCH, PITCH)
                continue
            marker = aruco.drawMarker(dictionary, marker_id, MARKER_MODULES)
            marker_id += 1
            for marker_row, marker_column in zip(*(marker == 0).nonzero()):
                ctx.rectangle(
                    x + inset + marker_column * module,
                    y + inset + marker_row * module,
                    module,
                    module,
                )
    ctx.set_source_rgb(0, 0, 0)
    ctx.fill()


def draw_cut_line(ctx):
    left = (PAGE_WIDTH - CARRIER_WIDTH) / 2
    top = (PAGE_HEIGHT - CARRIER_HEIGHT) / 2
    right, bottom = left + CARRIER_WIDTH, top + CARRIER_HEIGHT
    r = CORNER_RADIUS
    ctx.new_sub_path()
    for x, y, start in (
        (right - r, top + r, -math.pi / 2),
        (right - r, bottom - r, 0),
        (left + r, bottom - r, math.pi / 2),
        (left + r, top + r, math.pi),
    ):
        ctx.arc(x, y, r, start, start + math.pi / 2)
    ctx.close_path()
    ctx.set_source_rgb(0.33, 0.33, 0.33)
    ctx.set_line_width(0.18)
    ctx.stroke()


def label(ctx, x, baseline, value, size):
    ctx.set_font_size(size)
    ctx.move_to(x, baseline)
    ctx.show_text(value)


def draw_print_notes(ctx):
    ctx.select_font_face("Noto Sans CJK KR")
    ctx.set_source_rgb(0.13, 0.13, 0.13)
    label(ctx, 38.5, 9.2, "NERO G2 ChArUco 카메라 보정판", 4.5)
    label(ctx, 38.5, 15.6, "A4 가로 · 실제 크기 100% · 8 × 6칸 · 피치 25 mm · ArUco 17.5 mm", 3.4)
    label(ctx, 38.5, 197.0, "재단선 220 × 170 mm · 모서리 R3", 3.4)
    label(ctx, 38.5, 202.6, "인쇄 후 50 mm 눈금과 가로·세로의 한 칸을 자로 확인하세요.", 3.2)

    x, y = 208.5, 200.0
    label(ctx, x, 196.8, "인쇄 확인 50 mm", 3.2)
    ctx.set_line_width(0.25)
    ctx.move_to(x, y)
    ctx.line_to(x + 50, y)
    for tick in (x, x + 50):
        ctx.move_to(tick, y - 1.4)
        ctx.line_to(tick, y + 1.4)
    ctx.stroke()


def main():
    with cairo.PDFSurface(str(OUTPUT), PAGE_WIDTH * PT_PER_MM, PAGE_HEIGHT * PT_PER_MM) as surface:
        surface.set_metadata(cairo.PDF_METADATA_TITLE, "NERO G2 ChArUco calibration insert")
        ctx = cairo.Context(surface)
        ctx.scale(PT_PER_MM, PT_PER_MM)
        draw_board(ctx)
        draw_cut_line(ctx)
        draw_print_notes(ctx)
        ctx.show_page()


if __name__ == "__main__":
    main()
