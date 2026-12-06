#!/usr/bin/env python3
"""
Generate the technical datasheet PDF for TraceLink R1.

Outputs:
  docs/TraceLink-R1_Datasheet.pdf

Usage:
  python3 tools/generate_datasheet.py
"""

from __future__ import annotations

import ctypes
import io
import math
import zipfile
from enum import IntEnum
from pathlib import Path
from xml.sax.saxutils import escape

import cairo

# ---------------------------------------------------------------------------
# Pango + PangoCairo ctypes bindings (no python3-gi-cairo required)
# ---------------------------------------------------------------------------
_libgobj = ctypes.CDLL("libgobject-2.0.so.0")
_libpango = ctypes.CDLL("libpango-1.0.so.0")
_libpangocairo = ctypes.CDLL("libpangocairo-1.0.so.0")

_libgobj.g_object_unref.argtypes = [ctypes.c_void_p]

_libpangocairo.pango_cairo_create_layout.argtypes = [ctypes.c_void_p]
_libpangocairo.pango_cairo_create_layout.restype = ctypes.c_void_p
_libpangocairo.pango_cairo_update_layout.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
_libpangocairo.pango_cairo_show_layout.argtypes = [ctypes.c_void_p, ctypes.c_void_p]

_libpango.pango_font_description_from_string.argtypes = [ctypes.c_char_p]
_libpango.pango_font_description_from_string.restype = ctypes.c_void_p
_libpango.pango_font_description_free.argtypes = [ctypes.c_void_p]
_libpango.pango_layout_set_font_description.argtypes = [ctypes.c_void_p, ctypes.c_void_p]
_libpango.pango_layout_set_width.argtypes = [ctypes.c_void_p, ctypes.c_int]
_libpango.pango_layout_set_wrap.argtypes = [ctypes.c_void_p, ctypes.c_int]
_libpango.pango_layout_set_alignment.argtypes = [ctypes.c_void_p, ctypes.c_int]
_libpango.pango_layout_set_spacing.argtypes = [ctypes.c_void_p, ctypes.c_int]
_libpango.pango_layout_set_text.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
_libpango.pango_layout_set_markup.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]


class _PangoRect(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_int),
        ("y", ctypes.c_int),
        ("width", ctypes.c_int),
        ("height", ctypes.c_int),
    ]


_libpango.pango_layout_get_extents.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(_PangoRect), ctypes.POINTER(_PangoRect)
]

_PANGO_SCALE = 1024


class Align(IntEnum):
    LEFT = 0
    CENTER = 1
    RIGHT = 2


def _cairo_ptr(cr: cairo.Context) -> int:
    return ctypes.c_void_p.from_address(id(cr) + ctypes.sizeof(ctypes.c_ssize_t) * 2).value


# ---------------------------------------------------------------------------
# Paths & Metadata
# ---------------------------------------------------------------------------
REPO_ROOT = Path(__file__).resolve().parent.parent
DOCS_DIR = REPO_ROOT / "docs"
SCHEMATIC_PATH = DOCS_DIR / "schematic_pinout.png"
CAD_PATH = REPO_ROOT / "cad" / "3d" / "beacon2.FCStd"
OUTPUT_PDF = DOCS_DIR / "TraceLink-R1_Datasheet.pdf"

DOC_META = {
    "part_number": "TraceLink R1",
    "title": "TraceLink R1 Datasheet",
    "subtitle": "Handheld rescuer tracker, path backtracker, and LoRa sensor link",
    "doc_id": "BHL-TL-2026-01",
    "rev": "0.2",
    "date": "2026-12-06",
    "org": "BEST Hacking League",
}

# ---------------------------------------------------------------------------
# Page Geometry & Minimalist Palette
# ---------------------------------------------------------------------------
MM = 72.0 / 25.4
PAGE_W = 210.0 * MM
PAGE_H = 297.0 * MM

MARGIN_L = 18.0 * MM
MARGIN_R = 18.0 * MM
CONTENT_W = PAGE_W - MARGIN_L - MARGIN_R  # 174 mm (~493 pt)
HEADER_Y = 11.5 * MM
TOP_Y = 23.0 * MM
FOOTER_Y = PAGE_H - 12.5 * MM
BOTTOM_LIMIT = PAGE_H - 19.0 * MM

C_BLACK = (0.090, 0.102, 0.118)     # #171A1E Primary ink
C_TEXT = (0.165, 0.188, 0.216)      # #2A3037 Body text
C_MUTED = (0.400, 0.435, 0.478)     # #666F7A Secondary / captions
C_RULE = (0.765, 0.788, 0.820)      # #C3C9D1 Hairline rules
C_RULE_DARK = (0.220, 0.247, 0.278) # #383F47 Table top/bottom rules
C_HDR_BG = (0.945, 0.953, 0.961)    # #F1F3F5 Table header / subtle tint
C_ALT_BG = (0.978, 0.982, 0.986)    # #F9FAFB Faint zebra tint
C_NOTE_BG = (0.965, 0.969, 0.973)   # #F6F7F8 Note block background
C_ACCENT = (0.635, 0.157, 0.275)    # #A22846 Accent
C_WHITE = (1.0, 1.0, 1.0)

FONT_SANS = "Fira Sans"
FONT_MONO = "Fira Mono"


# ---------------------------------------------------------------------------
# Typography & Primitive Helpers
# ---------------------------------------------------------------------------
def set_rgb(cr: cairo.Context, col: tuple[float, float, float], alpha: float = 1.0) -> None:
    cr.set_source_rgba(col[0], col[1], col[2], alpha)


def fill_rect(
    cr: cairo.Context,
    x: float, y: float, w: float, h: float,
    fill: tuple[float, float, float] | None = None,
    stroke: tuple[float, float, float] | None = None,
    lw: float = 0.5,
    alpha: float = 1.0,
) -> None:
    cr.rectangle(x, y, w, h)
    if fill is not None:
        set_rgb(cr, fill, alpha)
        if stroke is not None:
            cr.fill_preserve()
        else:
            cr.fill()
    if stroke is not None:
        set_rgb(cr, stroke)
        cr.set_line_width(lw)
        cr.stroke()


def hline(
    cr: cairo.Context, x: float, y: float, w: float,
    col: tuple[float, float, float] = C_RULE, lw: float = 0.5
) -> None:
    set_rgb(cr, col)
    cr.set_line_width(lw)
    cr.move_to(x, y)
    cr.line_to(x + w, y)
    cr.stroke()


def make_layout(
    cr: cairo.Context,
    text: str,
    width: float,
    font_family: str = FONT_SANS,
    size_pt: float = 9.0,
    weight: str = "Normal",
    align: Align = Align.LEFT,
    line_spacing: float = 1.26,
    is_markup: bool = False,
) -> tuple[int, float]:
    cptr = _cairo_ptr(cr)
    layout = _libpangocairo.pango_cairo_create_layout(cptr)
    if width > 0:
        _libpango.pango_layout_set_width(layout, int(width * _PANGO_SCALE))
    _libpango.pango_layout_set_wrap(layout, 2)
    _libpango.pango_layout_set_alignment(layout, int(align))
    _libpango.pango_layout_set_spacing(layout, int((size_pt * (line_spacing - 1.0)) * _PANGO_SCALE))

    desc = _libpango.pango_font_description_from_string(f"{font_family} {weight} {size_pt}".encode("utf-8"))
    _libpango.pango_layout_set_font_description(layout, desc)
    _libpango.pango_font_description_free(desc)

    encoded = text.encode("utf-8")
    if is_markup:
        _libpango.pango_layout_set_markup(layout, encoded, -1)
    else:
        _libpango.pango_layout_set_text(layout, encoded, -1)

    _libpangocairo.pango_cairo_update_layout(cptr, layout)
    logical = _PangoRect()
    _libpango.pango_layout_get_extents(layout, None, ctypes.byref(logical))
    return layout, logical.height / _PANGO_SCALE


def measure_text(
    cr: cairo.Context,
    text: str,
    width: float,
    font_family: str = FONT_SANS,
    size_pt: float = 9.0,
    weight: str = "Normal",
    align: Align = Align.LEFT,
    line_spacing: float = 1.26,
    is_markup: bool = False,
) -> float:
    layout, h = make_layout(cr, text, width, font_family, size_pt, weight, align, line_spacing, is_markup)
    _libgobj.g_object_unref(layout)
    return h


def draw_text(
    cr: cairo.Context,
    x: float, y: float,
    text: str,
    width: float,
    color: tuple[float, float, float] = C_TEXT,
    font_family: str = FONT_SANS,
    size_pt: float = 9.0,
    weight: str = "Normal",
    align: Align = Align.LEFT,
    line_spacing: float = 1.26,
    is_markup: bool = False,
) -> float:
    layout, h = make_layout(cr, text, width, font_family, size_pt, weight, align, line_spacing, is_markup)
    cr.save()
    cr.move_to(x, y)
    set_rgb(cr, color)
    _libpangocairo.pango_cairo_show_layout(_cairo_ptr(cr), layout)
    cr.restore()
    _libgobj.g_object_unref(layout)
    return h


def draw_chrome(cr: cairo.Context, page_num: int, total_pages: int, section_label: str) -> None:
    if page_num > 1:
        draw_text(
            cr, MARGIN_L, HEADER_Y, DOC_META["title"],
            CONTENT_W * 0.50, color=C_MUTED, size_pt=7.8
        )
        draw_text(
            cr, MARGIN_L + CONTENT_W * 0.50, HEADER_Y, section_label,
            CONTENT_W * 0.50, color=C_MUTED, size_pt=7.8, align=Align.RIGHT
        )
        hline(cr, MARGIN_L, HEADER_Y + 12.5, CONTENT_W, C_RULE, 0.45)

    hline(cr, MARGIN_L, FOOTER_Y - 5.0, CONTENT_W, C_RULE, 0.45)
    draw_text(
        cr, MARGIN_L, FOOTER_Y, f"{DOC_META['doc_id']} · Rev {DOC_META['rev']} · {DOC_META['date']}",
        CONTENT_W * 0.65, color=C_MUTED, size_pt=7.5
    )
    draw_text(
        cr, MARGIN_L + CONTENT_W * 0.65, FOOTER_Y, f"{page_num} / {total_pages}",
        CONTENT_W * 0.35, color=C_MUTED, size_pt=7.5, align=Align.RIGHT
    )


def draw_chapter_title(cr: cairo.Context, x: float, y: float, w: float, num: str, title: str) -> float:
    h = draw_text(
        cr, x, y,
        f"<span foreground='#A22846'>{escape(num)}.</span>  {escape(title)}",
        w, color=C_BLACK, size_pt=14.0, weight="SemiBold", is_markup=True
    )
    hline(cr, x, y + h + 3.0, w, C_RULE_DARK, 0.75)
    return y + h + 11.0


def draw_section_title(cr: cairo.Context, x: float, y: float, w: float, title: str) -> float:
    h = draw_text(cr, x, y, title, w, color=C_BLACK, size_pt=10.5, weight="SemiBold")
    return y + h + 4.5


def draw_bullets(
    cr: cairo.Context, x: float, y: float, w: float, items: list[str],
    size_pt: float = 8.6, gap: float = 3.5
) -> float:
    cur_y = y
    for item in items:
        set_rgb(cr, C_MUTED)
        cr.new_sub_path()
        cr.arc(x + 3.0, cur_y + size_pt * 0.56, 1.4, 0, 2 * math.pi)
        cr.fill()
        h = draw_text(
            cr, x + 10.0, cur_y, item, w - 10.0,
            color=C_TEXT, size_pt=size_pt, line_spacing=1.25, is_markup=True
        )
        cur_y += h + gap
    return cur_y + 4.0


def draw_note(
    cr: cairo.Context, x: float, y: float, w: float, label: str, body: str,
    is_warning: bool = False
) -> float:
    pad_x = 9.0
    pad_y = 6.5
    lbl_col = C_ACCENT if is_warning else C_BLACK
    lh = measure_text(cr, label, w - 2 * pad_x, size_pt=7.8, weight="Bold")
    bh = measure_text(cr, body, w - 2 * pad_x, size_pt=8.2, line_spacing=1.25, is_markup=True)
    box_h = pad_y * 2 + lh + 2.5 + bh

    fill_rect(cr, x, y, w, box_h, C_NOTE_BG, stroke=C_RULE, lw=0.45)
    fill_rect(cr, x, y, 2.2, box_h, C_ACCENT if is_warning else C_RULE_DARK)
    draw_text(cr, x + pad_x + 1.0, y + pad_y, label, w - 2 * pad_x, color=lbl_col, size_pt=7.8, weight="Bold")
    draw_text(
        cr, x + pad_x + 1.0, y + pad_y + lh + 2.5, body, w - 2 * pad_x,
        color=C_TEXT, size_pt=8.2, line_spacing=1.25, is_markup=True
    )
    return y + box_h + 9.0


def draw_table(
    cr: cairo.Context,
    x: float, y: float,
    col_widths: list[float],
    headers: list[str],
    rows: list[list[str] | tuple[str, str]],
    alignments: list[Align] | None = None,
    mono_cols: set[int] | None = None,
    bold_cols: set[int] | None = None,
    font_size: float = 8.0,
    pad_x: float = 5.0,
    pad_y: float = 3.4,
    after_gap: float = 10.0,
) -> float:
    total_w = sum(col_widths)
    if alignments is None:
        alignments = [Align.LEFT] * len(headers)
    if mono_cols is None:
        mono_cols = set()
    if bold_cols is None:
        bold_cols = set()

    cur_y = y

    hdr_h = max(
        measure_text(
            cr, h, col_widths[i] - 2 * pad_x, size_pt=font_size, weight="SemiBold",
            align=alignments[i], line_spacing=1.18
        )
        for i, h in enumerate(headers)
    ) + 2 * pad_y

    fill_rect(cr, x, cur_y, total_w, hdr_h, C_HDR_BG)
    hline(cr, x, cur_y, total_w, C_RULE_DARK, 0.85)
    hline(cr, x, cur_y + hdr_h, total_w, C_RULE_DARK, 0.65)

    cx = x
    for i, hdr in enumerate(headers):
        draw_text(
            cr, cx + pad_x, cur_y + pad_y, hdr, col_widths[i] - 2 * pad_x,
            color=C_BLACK, size_pt=font_size, weight="SemiBold", align=alignments[i], line_spacing=1.18
        )
        cx += col_widths[i]
    cur_y += hdr_h

    zebra = 0
    for row in rows:
        if isinstance(row, tuple) and len(row) == 2 and row[0] == "GROUP":
            gh = measure_text(cr, row[1], total_w - 2 * pad_x, size_pt=font_size, weight="SemiBold")
            rh = gh + 2 * (pad_y * 0.9)
            fill_rect(cr, x, cur_y, total_w, rh, C_HDR_BG)
            hline(cr, x, cur_y + rh, total_w, C_RULE, 0.45)
            draw_text(
                cr, x + pad_x, cur_y + pad_y * 0.9, row[1], total_w - 2 * pad_x,
                color=C_BLACK, size_pt=font_size, weight="SemiBold"
            )
            cur_y += rh
            zebra = 0
            continue

        assert isinstance(row, list)
        rh = max(
            measure_text(
                cr, val, col_widths[i] - 2 * pad_x,
                font_family=FONT_MONO if i in mono_cols else FONT_SANS,
                size_pt=(font_size - 0.3) if i in mono_cols else font_size,
                weight="SemiBold" if i in bold_cols else "Normal",
                align=alignments[i], line_spacing=1.18
            )
            for i, val in enumerate(row)
        ) + 2 * pad_y

        if zebra % 2 == 1:
            fill_rect(cr, x, cur_y, total_w, rh, C_ALT_BG)

        cx = x
        for i, val in enumerate(row):
            fam = FONT_MONO if i in mono_cols else FONT_SANS
            fsize = (font_size - 0.3) if i in mono_cols else font_size
            wt = "SemiBold" if i in bold_cols else "Normal"
            stripped = val.strip()
            if stripped in ("—", "Unused", "NC"):
                col_txt = C_MUTED
            elif i in bold_cols:
                col_txt = C_BLACK
            else:
                col_txt = C_TEXT
            draw_text(
                cr, cx + pad_x, cur_y + pad_y, val, col_widths[i] - 2 * pad_x,
                color=col_txt, font_family=fam, size_pt=fsize, weight=wt,
                align=alignments[i], line_spacing=1.18
            )
            cx += col_widths[i]

        cur_y += rh
        hline(cr, x, cur_y, total_w, C_RULE, 0.35)
        zebra += 1

    hline(cr, x, cur_y, total_w, C_RULE_DARK, 0.85)
    return cur_y + after_gap


# ---------------------------------------------------------------------------
# Diagrams & Figures
# ---------------------------------------------------------------------------
def draw_arrow(
    cr: cairo.Context, x1: float, y1: float, x2: float, y2: float,
    color: tuple[float, float, float] = C_BLACK, lw: float = 0.7, bidirectional: bool = False
) -> None:
    set_rgb(cr, color)
    cr.set_line_width(lw)
    cr.move_to(x1, y1)
    cr.line_to(x2, y2)
    cr.stroke()

    def head(ax: float, ay: float, bx: float, by: float) -> None:
        ang = math.atan2(by - ay, bx - ax)
        sz = 4.0
        cr.move_to(bx, by)
        cr.line_to(bx - sz * math.cos(ang - 0.36), by - sz * math.sin(ang - 0.36))
        cr.line_to(bx - sz * math.cos(ang + 0.36), by - sz * math.sin(ang + 0.36))
        cr.close_path()
        cr.fill()

    head(x1, y1, x2, y2)
    if bidirectional:
        head(x2, y2, x1, y1)


def draw_system_architecture(cr: cairo.Context, x: float, y: float, w: float, h: float) -> float:
    fill_rect(cr, x, y, w, h, C_WHITE, stroke=C_RULE, lw=0.6)

    pwr_w = w - 24.0
    pwr_x = x + 12.0
    pwr_y = y + 10.0
    pwr_h = 20.0
    fill_rect(cr, pwr_x, pwr_y, pwr_w, pwr_h, C_HDR_BG, stroke=C_RULE_DARK, lw=0.7)
    draw_text(
        cr, pwr_x + 4, pwr_y + 4.5,
        "Power: USB VBUS (5 V) or Battery VSYS (1.8–5.5 V)  →  3V3_OUT (Pin 36, max 300 mA)",
        pwr_w - 8, color=C_BLACK, font_family=FONT_MONO, size_pt=6.7, align=Align.CENTER
    )

    mcu_w, mcu_h = 152.0, 112.0
    mcu_x = x + (w - mcu_w) / 2.0
    mcu_y = y + 44.0
    fill_rect(cr, mcu_x, mcu_y, mcu_w, mcu_h, C_WHITE, stroke=C_BLACK, lw=1.2)
    fill_rect(cr, mcu_x, mcu_y, mcu_w, 19.0, C_HDR_BG, stroke=C_BLACK, lw=0.8)
    draw_text(
        cr, mcu_x + 4, mcu_y + 4.0, "Raspberry Pi Pico W (A1)",
        mcu_w - 8, color=C_BLACK, size_pt=8.0, weight="Bold", align=Align.CENTER
    )
    draw_text(
        cr, mcu_x + 6, mcu_y + 25.0,
        "RP2040 Dual-Core @ 133 MHz\n264 KB SRAM · 2 MB Flash\nWi-Fi Chip (CYW43439)\n\n"
        "Tracks movement trace, reads\nsensors, drives screen & radio",
        mcu_w - 12, color=C_TEXT, size_pt=6.8, align=Align.CENTER, line_spacing=1.20
    )

    draw_arrow(cr, x + w / 2.0, pwr_y + pwr_h, x + w / 2.0, mcu_y, color=C_BLACK, lw=0.8)

    bw, bh = 128.0, 34.0
    lx = x + 12.0
    left_nodes = [
        ("MPU-6050 Motion Sensor", "Trace & impact · I2C0 (GP4/5)", True),
        ("MQ-2 Gas / Smoke", "Air hazard · ADC1 (GP27)", False),
        ("SW1 Alert Button", "Manual help · GP0 to GND", False),
    ]
    ly = y + 44.0
    for title, sub, bidir in left_nodes:
        fill_rect(cr, lx, ly, bw, bh, C_WHITE, stroke=C_RULE_DARK, lw=0.8)
        draw_text(
            cr, lx + 4, ly + 5.0, f"<b>{escape(title)}</b>\n<span size='small'>{escape(sub)}</span>",
            bw - 8, color=C_BLACK, size_pt=7.0, align=Align.CENTER, line_spacing=1.18, is_markup=True
        )
        ty = min(mcu_y + mcu_h - 10.0, max(mcu_y + 22.0, ly + bh / 2.0))
        draw_arrow(cr, lx + bw, ly + bh / 2.0, mcu_x, ty, color=C_BLACK, lw=0.75, bidirectional=bidir)
        ly += bh + 9.0

    rx = x + w - bw - 12.0
    right_nodes = [
        ("SX1278 LoRa (433 MHz)", "Team radio · SPI0 (GP16–21)", True, False),
        ("2.2\" TFT Screen (ILI9341)", "Trail & HUD · SPI1 (GP9–14)", False, False),
        ("Free Pins (Extra Sensors)", "GP1–3, GP6–8, GP15, GP22, ADC0/2", True, True),
    ]
    ry = y + 44.0
    for title, sub, bidir, dashed in right_nodes:
        if dashed:
            cr.save()
            cr.set_dash([3.5, 2.5])
            fill_rect(cr, rx, ry, bw, bh, C_ALT_BG, stroke=C_MUTED, lw=0.7)
            cr.restore()
        else:
            fill_rect(cr, rx, ry, bw, bh, C_WHITE, stroke=C_RULE_DARK, lw=0.8)
        draw_text(
            cr, rx + 4, ry + 5.0, f"<b>{escape(title)}</b>\n<span size='small'>{escape(sub)}</span>",
            bw - 8, color=C_MUTED if dashed else C_BLACK, size_pt=7.0, align=Align.CENTER,
            line_spacing=1.18, is_markup=True
        )
        ty = min(mcu_y + mcu_h - 10.0, max(mcu_y + 22.0, ry + bh / 2.0))
        draw_arrow(
            cr, mcu_x + mcu_w, ty, rx, ry + bh / 2.0,
            color=C_MUTED if dashed else C_BLACK, lw=0.75, bidirectional=bidir
        )
        ry += bh + 9.0

    draw_text(
        cr, x + 8, y + h - 14.0,
        "Figure 1.1: TraceLink R1 hardware blocks and Pico W connections.",
        w - 16, color=C_MUTED, size_pt=7.5, align=Align.CENTER
    )
    return y + h + 10.0


def draw_register_frame(cr: cairo.Context, x: float, y: float, w: float) -> float:
    inner_x = x + 10.0
    inner_w = w - 20.0
    col_w = inner_w / 3.0

    bit_labels = ["Byte 0  (Bits 23..16)", "Byte 1  (Bits 15..8)", "Byte 2  (Bits 7..0)"]
    for i, bl in enumerate(bit_labels):
        draw_text(
            cr, inner_x + i * col_w, y, bl, col_w,
            color=C_MUTED, font_family=FONT_MONO, size_pt=7.2, align=Align.CENTER
        )

    box_y = y + 13.0
    box_h = 34.0
    fields = [
        ("signal_type", "uint8 (0x01 .. 0x03)", C_HDR_BG),
        ("device_id [high]", "int16 MSB (Big-Endian)", C_WHITE),
        ("device_id [low]", "int16 LSB (Big-Endian)", C_WHITE),
    ]
    for i, (fn, fsub, bg) in enumerate(fields):
        bx = inner_x + i * col_w
        fill_rect(cr, bx, box_y, col_w, box_h, bg, stroke=C_BLACK, lw=0.8)
        draw_text(
            cr, bx + 4, box_y + 5.5,
            f"<b>{escape(fn)}</b>\n{escape(fsub)}",
            col_w - 8, color=C_BLACK, font_family=FONT_MONO, size_pt=7.2,
            align=Align.CENTER, line_spacing=1.22, is_markup=True
        )

    cap_y = box_y + box_h + 5.0
    draw_text(
        cr, x, cap_y,
        "Figure 4.1: 3-byte LoRa packet layout (bhl::SosPacket in src/include/lora.hpp).",
        w, color=C_MUTED, size_pt=7.6, align=Align.CENTER
    )
    return cap_y + 16.0


def draw_image_surface(
    cr: cairo.Context, x: float, y: float, w: float, max_h: float,
    surf: cairo.ImageSurface, caption: str
) -> float:
    iw, ih = surf.get_width(), surf.get_height()
    pad = 6.0
    avail_w = w - 2 * pad
    avail_h = max_h - 2 * pad
    scale = min(avail_w / iw, avail_h / ih)
    dw, dh = iw * scale, ih * scale
    box_h = dh + 2 * pad

    fill_rect(cr, x, y, w, box_h, C_WHITE, stroke=C_RULE, lw=0.6)
    cr.save()
    cr.translate(x + (w - dw) / 2.0, y + pad)
    cr.scale(scale, scale)
    cr.set_source_surface(surf, 0, 0)
    cr.get_source().set_filter(cairo.FILTER_BEST)
    cr.paint()
    cr.restore()

    cap_y = y + box_h + 5.0
    ch = draw_text(cr, x, cap_y, caption, w, color=C_MUTED, size_pt=7.6, align=Align.CENTER)
    return cap_y + ch + 8.0


def load_cad_thumbnail() -> cairo.ImageSurface | None:
    if not CAD_PATH.exists():
        return None
    try:
        with zipfile.ZipFile(CAD_PATH) as zf:
            if "thumbnails/Thumbnail.png" not in zf.namelist():
                return None
            raw = zf.read("thumbnails/Thumbnail.png")
            return cairo.ImageSurface.create_from_png(io.BytesIO(raw))
    except Exception:
        return None


# ---------------------------------------------------------------------------
# Pages 1 .. 8
# ---------------------------------------------------------------------------
def build_page_1(cr: cairo.Context, total_pages: int) -> None:
    """Page 1: Cover & System Diagram."""
    fill_rect(cr, MARGIN_L, 20.0 * MM, 34.0, 3.5, C_ACCENT)
    draw_text(
        cr, MARGIN_L, 24.5 * MM,
        "BEST HACKING LEAGUE  ·  HARDWARE DOCUMENTATION",
        CONTENT_W, color=C_MUTED, size_pt=8.2, weight="SemiBold"
    )

    y = 35.0 * MM
    h1 = draw_text(cr, MARGIN_L, y, DOC_META["part_number"], CONTENT_W, color=C_BLACK, size_pt=26.0, weight="Bold")
    y += h1 + 4.0
    h2 = draw_text(cr, MARGIN_L, y, DOC_META["subtitle"], CONTENT_W, color=C_MUTED, size_pt=11.5, weight="Normal")
    y += h2 + 12.0
    hline(cr, MARGIN_L, y, CONTENT_W, C_RULE_DARK, 0.8)
    y += 14.0

    intro = (
        "<b>TraceLink R1</b> is a handheld device carried by rescuers when working without power, "
        "cell coverage, or GPS—such as inside smoke-filled buildings, tunnels, or collapsed structures. "
        "It records the rescuer's path from the entry point on a color screen so they can backtrack their "
        "way back out, reads local gas and motion sensors, and sends alerts and sensor data between "
        "rescuers over 433 MHz LoRa radio so team members can locate and check on each other."
    )
    ha = draw_text(cr, MARGIN_L, y, intro, CONTENT_W, color=C_TEXT, size_pt=9.4, line_spacing=1.32, is_markup=True)
    y += ha + 18.0

    y = draw_system_architecture(cr, MARGIN_L, y, CONTENT_W, 214.0)

    col_y = PAGE_H - 68.0 * MM
    hline(cr, MARGIN_L, col_y, CONTENT_W, C_RULE, 0.6)
    col_y += 8.0
    draw_table(
        cr, MARGIN_L, col_y,
        [88.0, 96.0, 86.0, CONTENT_W - 270.0],
        ["Model", "Document ID", "Date", "Main Hardware"],
        [[DOC_META["part_number"], DOC_META["doc_id"], DOC_META["date"], "Pico W + SX1278 + ILI9341 + MPU-6050"]],
        mono_cols={1, 2},
        bold_cols={0},
        font_size=8.0,
        pad_y=3.8,
    )
    draw_text(
        cr, MARGIN_L, PAGE_H - 34.0 * MM,
        "Note: Prototype documentation covering the current Pico W hardware, KiCad wiring schematic, "
        "firmware drivers, and FreeCAD enclosure model (cad/3d/beacon2.FCStd).",
        CONTENT_W, color=C_MUTED, size_pt=7.8, line_spacing=1.24
    )
    draw_chrome(cr, 1, total_pages, "")


def build_page_2(cr: cairo.Context, total_pages: int) -> None:
    """Page 2: Contents & Plain-Language Overview."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "Contents", "What Is Inside")

    toc_rows = [
        ["1", "Overview — What TraceLink R1 Does & Parts Used", "2"],
        ["2", "Wiring Schematic, Notes & Readable Pinout Tables", "3 – 5"],
        ["3", "Power Limits & Bus Settings", "6"],
        ["4", "Movement Backtracking & LoRa Radio Link", "7"],
        ["5", "3D Enclosure & Parts List (BOM)", "8"],
    ]
    y = draw_table(
        cr, MARGIN_L, y,
        [36.0, CONTENT_W - 86.0, 50.0],
        ["Sec.", "Section", "Pages"],
        toc_rows,
        alignments=[Align.CENTER, Align.LEFT, Align.RIGHT],
        mono_cols={0, 2},
        font_size=8.2,
        pad_y=3.2,
        after_gap=14.0,
    )

    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "1", "Overview")
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "1.1  What TraceLink R1 Does")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Find Each Other:</b> Each rescuer carries a unit. The 433 MHz LoRa radio links teammates directly without Wi-Fi or cell towers, showing sender ID, signal strength (RSSI/SNR), and help alerts.",
            "<b>Backtrack Out of Danger:</b> The MPU-6050 motion sensor tracks movement from the starting point and draws a live 2D breadcrumb trail on the 320×240 screen, auto-zooming so the path back to the exit stays visible in zero visibility.",
            "<b>Read Hazard Sensors:</b> Checks local smoke/flammable gas levels (MQ-2) and sudden impacts or falls (MPU-6050), with screen slots for temperature, humidity, pressure, and CO2.",
            "<b>Share Data Between Rescuers:</b> Sends alerts and status packets over 433 MHz LoRa to other TraceLink R1 units and compatible ESP32 responder handhelds.",
        ],
        size_pt=8.6,
        gap=4.0,
    )

    y += 4.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "1.2  Hardware & Code Map")
    draw_table(
        cr, MARGIN_L, y,
        [76.0, 124.0, 68.0, 146.0, CONTENT_W - 414.0],
        ["Part", "Module / Chip", "Bus", "Code File", "Status"],
        [
            ["Controller", "Raspberry Pi Pico W", "—", "src/source/main.cpp", "Working"],
            ["LoRa Radio", "SX1278 (433 MHz)", "SPI0", "src/include/lora.hpp", "Working"],
            ["Color Screen", "ILI9341 2.2\" TFT", "SPI1", "src/include/display_driver.hpp", "Working"],
            ["Motion Sensor", "MPU-6050 (6-axis)", "I2C0", "src/include/mpu6050_driver.hpp", "Working"],
            ["Gas Sensor", "MQ-2 Analog", "ADC1", "src/source/main.cpp", "Check 5V"],
            ["Alert Button", "SW1 Push-Button", "GP0", "src/source/main.cpp", "Wired"],
            ["Peer Mockup", "ESP32 + 16x2 LCD", "LoRa", "esp32-mockup/main.py", "Working"],
            ["Enclosure", "3D-Printed Shell", "—", "cad/3d/beacon2.FCStd", "Modeled"],
        ],
        mono_cols={2, 3},
        bold_cols={0},
        font_size=7.8,
        pad_x=4.5,
        pad_y=3.2,
    )
    draw_chrome(cr, 2, total_pages, "1. Overview")


def build_page_3(cr: cairo.Context, total_pages: int) -> None:
    """Page 3: Wiring Schematic & Hardware Notes."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "2", "Wiring & Pinouts")
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.1  Prototype Schematic")

    if SCHEMATIC_PATH.exists():
        y = draw_image_surface(
            cr, MARGIN_L, y, CONTENT_W, 292.0,
            cairo.ImageSurface.create_from_png(str(SCHEMATIC_PATH)),
            "Figure 2.1: Current KiCad wiring diagram — Pico W (A1), LoRa SX1278, ILI9341 screen, MPU-6050, MQ-2, and SW1."
        )
    else:
        y = draw_note(cr, MARGIN_L, y, CONTENT_W, "NOTE", f"Schematic image missing: {escape(str(SCHEMATIC_PATH))}")

    y = draw_section_title(cr, MARGIN_L, y + 2.0, CONTENT_W, "2.2  Things to Watch Out For")
    y = draw_note(
        cr, MARGIN_L, y, CONTENT_W,
        "CHECK BEFORE POWERING UP",
        "1) <b>MQ-2 Gas Sensor Power:</b> Figure 2.1 wires MQ-2 VCC to the 3V3 pin, but most MQ-2 modules need <b>5 V</b> (~150 mA) to heat the sensor properly. If you power it from 5 V (VBUS/VSYS or boost), add a resistor divider on AO so GP27 never sees more than 3.3 V.\n"
        "2) <b>Screen Backlight (LED pin):</b> Figure 2.1 connects LCD LED directly to 3V3 (always on). In code, <tt>display_driver.hpp</tt> expects <b>GP13 (Pin 17)</b> so firmware can turn the backlight on and off.",
        is_warning=True,
    )
    draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Reserved Wi-Fi Pins:</b> On a Pico W, <tt>GP23</tt>, <tt>GP24</tt>, <tt>GP25</tt>, and <tt>GP29</tt> belong to the onboard wireless chip. Do not wire anything to them.",
            "<b>Free Pins for More Sensors:</b> <tt>GP1–GP3</tt>, <tt>GP6–GP8</tt>, <tt>GP15</tt>, <tt>GP22</tt>, <tt>GP26 (ADC0)</tt>, and <tt>GP28 (ADC2)</tt> are free (plus <tt>GP13</tt> if LED stays wired to 3V3).",
        ],
        size_pt=8.4,
        gap=3.5,
    )
    draw_chrome(cr, 3, total_pages, "2. Wiring & Pinouts")


def build_page_4(cr: cairo.Context, total_pages: int) -> None:
    """Page 4: Readable Pinout Tables — LoRa Radio & Color Screen."""
    y = TOP_Y
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.3  LoRa Radio Pinout (SX1278 · 433 MHz · SPI0)")
    ht = draw_text(
        cr, MARGIN_L, y,
        "Connects the 433 MHz LoRa radio module to Pico W SPI0 at 3.3 V (matches src/include/lora.hpp).",
        CONTENT_W, color=C_TEXT, size_pt=8.4, line_spacing=1.22
    )
    y += ht + 8.0

    pin_cols = [88.0, 60.0, 106.0, 44.0, CONTENT_W - 298.0]
    pin_hdr = ["Module Pin", "Pico Pin", "Pico Signal", "Dir", "What It Does"]
    pin_align = [Align.LEFT, Align.CENTER, Align.LEFT, Align.CENTER, Align.LEFT]

    lora_rows = [
        ["1  VCC (3V3)", "Pin 36", "3V3_OUT", "Power", "3.3 V power supply (do not use 5 V)"],
        ["2  MISO", "Pin 21", "GP16 (SPI0 RX)", "In", "Data from LoRa chip to Pico"],
        ["3  NSS (CS)", "Pin 22", "GP17 (SPI0 CSn)", "Out", "Chip select (pulled low for SPI transfers)"],
        ["4  SCK", "Pin 24", "GP18 (SPI0 SCK)", "Out", "SPI clock (4.0 MHz)"],
        ["5  MOSI", "Pin 25", "GP19 (SPI0 TX)", "Out", "Data from Pico to LoRa chip"],
        ["6  RST", "Pin 26", "GP20 (GPIO)", "Out", "Hardware reset (active low)"],
        ["7  DIO0", "Pin 27", "GP21 (IRQ)", "In", "Rising-edge interrupt on TX/RX done"],
        ["8  GND", "Pin 38", "GND", "Power", "Common ground (any Pico GND pin works)"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, lora_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=4.2, after_gap=18.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.4  Color Screen Pinout (ILI9341 2.2\" TFT · SPI1)")
    ht = draw_text(
        cr, MARGIN_L, y,
        "Connects the 320×240 screen to Pico W SPI1 with DMA (matches src/include/display_driver.hpp).",
        CONTENT_W, color=C_TEXT, size_pt=8.4, line_spacing=1.22
    )
    y += ht + 8.0

    lcd_rows = [
        ["1  VCC (3V3)", "Pin 36", "3V3_OUT", "Power", "3.3 V display logic supply"],
        ["2  SDO / MISO", "—", "Not Connected", "—", "Unused (driver only writes to screen)"],
        ["3  CS", "Pin 12", "GP9 (SPI1 CSn)", "Out", "Display chip select (active low)"],
        ["4  SCK", "Pin 14", "GP10 (SPI1 SCK)", "Out", "SPI clock (10–12.5 MHz)"],
        ["5  SDI / MOSI", "Pin 15", "GP11 (SPI1 TX)", "Out", "Pixel & command data (DMA enabled)"],
        ["6  DC / RS", "Pin 16", "GP12 (GPIO)", "Out", "Low = command, High = pixel data"],
        ["7  LED", "Pin 36*", "3V3_OUT / GP13*", "Power", "3V3 in schematic; GP13 (Pin 17) in code"],
        ["8  RST", "Pin 19", "GP14 (GPIO)", "Out", "Hardware screen reset (active low)"],
        ["9  GND", "Pin 38", "GND", "Power", "Common ground"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, lcd_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=4.2, after_gap=12.0,
    )

    draw_note(
        cr, MARGIN_L, y, CONTENT_W,
        "WIRING TIP",
        "Keep SPI1 display wires short (under ~15 cm) so 10–12.5 MHz pixel updates stay clean on a breadboard. "
        "All Pico GND pins (3, 8, 13, 18, 23, 28, 38) are connected together internally."
    )
    draw_chrome(cr, 4, total_pages, "2. Wiring & Pinouts")


def build_page_5(cr: cairo.Context, total_pages: int) -> None:
    """Page 5: Readable Pinout Tables — Sensors, Button & Pico W Summary."""
    y = TOP_Y
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.5  Motion Sensor Pinout (MPU-6050 · I2C0)")
    ht = draw_text(
        cr, MARGIN_L, y,
        "Tracks 3D tilt/rotation for path backtracking and impact detection (I2C address 0x68 with AD0 low).",
        CONTENT_W, color=C_TEXT, size_pt=8.4, line_spacing=1.22
    )
    y += ht + 8.0

    pin_cols = [88.0, 60.0, 106.0, 44.0, CONTENT_W - 298.0]
    pin_hdr = ["Module Pin", "Pico Pin", "Pico Signal", "Dir", "What It Does"]
    pin_align = [Align.LEFT, Align.CENTER, Align.LEFT, Align.CENTER, Align.LEFT]

    imu_rows = [
        ["1  VCC", "Pin 36", "3V3_OUT", "Power", "3.3 V sensor supply"],
        ["2  SDA", "Pin 6", "GP4 (I2C0 SDA)", "I/O", "I2C data line (400 kHz, internal pull-up)"],
        ["3  SCL", "Pin 7", "GP5 (I2C0 SCL)", "Out", "I2C clock line (400 kHz, internal pull-up)"],
        ["4  GND", "Pin 3", "GND", "Power", "Common ground (tie AD0 to GND for 0x68)"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, imu_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=4.0, after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.6  Gas Sensor (MQ-2) & Alert Button (SW1)")
    sensor_rows = [
        ("GROUP", "MQ-2 Smoke & Flammable Gas Sensor (ADC1)"),
        ["1  VCC", "Pin 36*", "3V3_OUT*", "Power", "Wired to 3V3 in schematic (check 5 V heater)"],
        ["2  AO", "Pin 32", "GP27 (ADC1)", "In", "Analog gas reading (0..3.3 V max!)"],
        ["3  DO", "—", "Not Connected", "—", "Unused digital threshold pin"],
        ["4  GND", "Pin 3", "GND", "Power", "Common ground"],
        ("GROUP", "SW1 Manual Help / SOS Button"),
        ["Side A", "Pin 1", "GP0 (GPIO)", "In", "Internal pull-up enabled; low when pressed"],
        ["Side B", "Pin 3", "GND", "Power", "Ground return for switch"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, sensor_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=3.8, after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.7  Pico W Pin Usage Overview")
    summary_rows = [
        ["GP0", "Pin 1", "SW1 Button", "Active-low manual alert input"],
        ["GP4 – GP5", "Pins 6 – 7", "I2C0 (MPU-6050)", "400 kHz Fast Mode (100 kHz fallback)"],
        ["GP9–12, GP14", "12, 14–16, 19", "SPI1 (ILI9341 TFT)", "Screen CS, SCK, MOSI, DC, RST"],
        ["GP13", "Pin 17", "TFT Backlight (opt.)", "Used in display_driver.hpp (3V3 in schematic)"],
        ["GP16 – GP21", "21, 22, 24–27", "SPI0 (SX1278 LoRa)", "MISO, NSS, SCK, MOSI, RST, DIO0"],
        ["GP27", "Pin 32", "ADC1 (MQ-2 AO)", "12-bit analog smoke/gas sampling"],
        ["GP1–3, 6–8, 15, 22, 26, 28", "Various", "Free GPIOs", "Available for BME280, CO2, GPS, or buzzer"],
        ["GP23, 24, 25, 29", "Internal", "Reserved (Wi-Fi)", "Used by CYW43439 wireless chip — do not use"],
    ]
    draw_table(
        cr, MARGIN_L, y,
        [108.0, 88.0, 102.0, CONTENT_W - 298.0],
        ["GPIO", "Pico Pins", "Assigned To", "Notes"],
        summary_rows,
        mono_cols={0, 1},
        bold_cols={2},
        font_size=7.6,
        pad_x=4.5,
        pad_y=3.0,
    )
    draw_chrome(cr, 5, total_pages, "2. Wiring & Pinouts")


def build_page_6(cr: cairo.Context, total_pages: int) -> None:
    """Page 6: Power Limits & Bus Settings."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "3", "Power & Bus Settings")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "3.1  Power Rails & Electrical Limits")
    y = draw_table(
        cr, MARGIN_L, y,
        [124.0, 96.0, 84.0, CONTENT_W - 304.0],
        ["Rail / Signal", "Pico Pin", "Allowed Range", "Notes"],
        [
            ["USB Power (VBUS)", "Pin 40", "4.5 – 5.5 V", "5 V from USB cable when plugged in"],
            ["Battery / Sys (VSYS)", "Pin 39", "1.8 – 5.5 V", "Feeds Pico onboard 3.3 V buck-boost"],
            ["3.3 V Output (3V3_OUT)", "Pin 36", "3.3 V · max 300 mA", "Powers LoRa, screen, and IMU"],
            ["GPIO / ADC Pins", "GP0 .. GP28", "0 – 3.3 V (3.63 max)", "Never feed 5 V directly into any GPIO"],
            ["LoRa TX Power", "SX1278 PA_BOOST", "+14 dBm (up to +20)", "Configured in bhl::LoRaConfig"],
        ],
        mono_cols={1, 2},
        bold_cols={0},
        font_size=7.9,
        pad_x=4.5,
        pad_y=3.4,
        after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "3.2  Bus Speeds & Addresses in Firmware")
    y = draw_table(
        cr, MARGIN_L, y,
        [52.0, 96.0, 96.0, 78.0, CONTENT_W - 322.0],
        ["Bus", "Device", "Speed / Rate", "Mode / Addr", "Driver Behavior"],
        [
            ["SPI0", "SX1278 LoRa", "4.0 MHz", "SPI Mode 0", "Software CS on GP17, DIO0 IRQ on GP21"],
            ["SPI1", "ILI9341 TFT", "12.5 MHz (10+ spec)", "Mode 0 (16-bit)", "DMA strip transfers (ping-pong buffers)"],
            ["I2C0", "MPU-6050 IMU", "400 kHz (100 fb)", "0x68 (AD0 low)", "Auto bus-recovery + 500 Hz gyro read rate"],
            ["ADC1", "MQ-2 AO", "12-bit SAR", "Single-ended", "0..4095 raw count on GP27 (0..3.3 V)"],
            ["GPIO0", "SW1 Button", "Digital input", "Pull-up", "Reads low when rescuer presses button"],
        ],
        mono_cols={0, 2, 3},
        bold_cols={1},
        font_size=7.8,
        pad_x=4.5,
        pad_y=3.4,
        after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "3.3  Battery & Power Budget Notes")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Main Power Consumers:</b> The 2.2\" screen backlight, the MQ-2 gas sensor heater (~150 mA at 5 V if always on), and LoRa transmit bursts draw the bulk of the power.",
            "<b>3V3_OUT Limit:</b> The Pico W onboard regulator supports up to <b>300 mA</b> for external modules. Keeping the MQ-2 heater on a separate 5 V / VSYS boost rail (gated or switched if needed) keeps 3V3 clean for the LoRa radio and IMU.",
            "<b>Portable Supply:</b> Designed to run off a single 18650 Li-Ion cell with a TP4056 charger and boost/step-down stage, or a USB power bank into VBUS/VSYS during testing.",
        ],
        size_pt=8.4,
        gap=4.0,
    )
    draw_chrome(cr, 6, total_pages, "3. Power & Bus Settings")


def build_page_7(cr: cairo.Context, total_pages: int) -> None:
    """Page 7: Movement Backtracking & LoRa Radio Protocol."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "4", "Tracking & Radio Link")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "4.1  How Movement Backtracking & HUD Work")
    blocks = [
        ("Entry Origin & Breadcrumb Trail:", "When calibrated at the entrance, the unit marks (0, 0) with two rings on the 320×240 map. As the rescuer moves, the MPU-6050 quaternion tracker integrates orientation and plots a continuous cyan trail. If the rescuer walks farther out, the map automatically zooms out so the entire trace back to the entrance stays visible."),
        ("Top Bar (Status & Environment):", "Shows system state (<tt>BOOT</tt>, <tt>CAL</tt>, <tt>READY</tt>, <tt>WAIT</tt>) plus five environmental fields: temperature, humidity, pressure, CO2, and gas ppm."),
        ("Bottom Bar (Team Radio & Distance):", "Left pill shows LoRa radio status and incoming alerts with sender ID and signal strength (<tt>RX:SOS_GAS #1234 -72dBm</tt>). Right pill shows current map zoom (<tt>Z</tt>) and straight-line distance from entry (<tt>D</tt> in meters)."),
        ("Device Identity:", "Each unit generates a repeatable 16-bit <tt>device_id</tt> (1000..9999) from its Pico flash ID so teammates can tell who sent an alert."),
    ]
    for head, body in blocks:
        h = draw_text(
            cr, MARGIN_L, y, f"<b>{escape(head)}</b> {body}", CONTENT_W,
            color=C_TEXT, size_pt=8.2, line_spacing=1.22, is_markup=True
        )
        y += h + 3.8

    y += 2.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "4.2  LoRa Radio Settings (SX1278)")
    y = draw_table(
        cr, MARGIN_L, y,
        [118.0, 108.0, 96.0, CONTENT_W - 322.0],
        ["Setting", "Config Field", "Value", "Why It Is Set This Way"],
        [
            ["Frequency", "frequency_hz", "433.000 MHz", "Matches SX1278 433 MHz modules & antennas"],
            ["Spreading Factor", "spreading_factor", "SF7", "Fast packets with good indoor range"],
            ["Bandwidth", "bandwidth", "125 kHz", "Standard narrowband LoRa channel"],
            ["Coding Rate", "coding_rate", "4/5", "Light error correction"],
            ["Sync Word", "sync_word", "0x12", "Private team network (ignores LoRaWAN)"],
            ["Preamble / CRC", "preamble_length", "8 sym · CRC ON", "Drops corrupted frames automatically"],
            ["TX Power", "tx_power_dbm", "+14 dBm", "Uses PA_BOOST pin (configurable to +20)"],
            ["ESP32 Interop", "esp32-mockup/config.py", "Same RF & frame", "Tested against ESP32 MicroPython unit"],
        ],
        mono_cols={1, 2},
        bold_cols={0},
        font_size=7.7,
        pad_x=4.5,
        pad_y=2.6,
        after_gap=9.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "4.3  Radio Packet Format (bhl::SosPacket)")
    y = draw_register_frame(cr, MARGIN_L, y, CONTENT_W)

    y = draw_table(
        cr, MARGIN_L, y,
        [44.0, 148.0, 118.0, CONTENT_W - 310.0],
        ["Byte 0", "Enum Name", "Trigger", "Meaning"],
        [
            ["0x01", "SignalType::kSosManual", "SW1 button / key [m]", "Rescuer pressed help / locate button"],
            ["0x02", "SignalType::kSosKinetic", "MPU-6050 / key [k]", "Hard impact, fall, or collapse tremor"],
            ["0x03", "SignalType::kSosGas", "MQ-2 / key [g]", "High smoke or flammable gas level"],
        ],
        mono_cols={0, 1},
        font_size=7.8,
        pad_x=4.5,
        pad_y=2.6,
        after_gap=7.0,
    )
    draw_text(
        cr, MARGIN_L, y,
        "Note: In src/source/main.cpp, set kEnableLora = true to enable live LoRa polling at boot. "
        "Next firmware revision extends this frame to broadcast full sensor readings between teammates.",
        CONTENT_W, color=C_MUTED, size_pt=7.7, line_spacing=1.22
    )
    draw_chrome(cr, 7, total_pages, "4. Tracking & Radio Link")


def build_page_8(cr: cairo.Context, total_pages: int) -> None:
    """Page 8: Enclosure (from FreeCAD model) & Parts List."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "5", "Enclosure & Parts List")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "5.1  3D Enclosure (cad/3d/beacon2.FCStd)")

    cad_surf = load_cad_thumbnail()
    if cad_surf is not None:
        table_w = CONTENT_W - 146.0
        img_x = MARGIN_L + table_w + 12.0
        img_w = 134.0
        draw_image_surface(
            cr, img_x, y, img_w, 140.0, cad_surf,
            "Figure 5.1: FreeCAD model preview."
        )
    else:
        table_w = CONTENT_W

    cad_rows = [
        ["Shell Width (X)", "80.0 mm", "Main body width"],
        ["Shell Height (Z)", "120.0 mm", "Main body height (126 mm w/ clamp)"],
        ["Shell Depth (Y)", "30.0 mm", "33.0 mm total with back clamp"],
        ["Front Wall / Fillet", "2 mm / R5", "5 mm rounded outer edges"],
        ["Front Cutouts", "3 openings", "Top TFT window, center button, bottom vent"],
        ["Top Features", "2 features", "Antenna hole + mounting clip/clamp"],
    ]
    y_tbl = draw_table(
        cr, MARGIN_L, y,
        [96.0, 76.0, table_w - 172.0],
        ["Feature", "Size", "Details (from CAD)"],
        cad_rows,
        mono_cols={1},
        bold_cols={0},
        font_size=7.7,
        pad_x=4.5,
        pad_y=3.2,
        after_gap=16.0,
    )
    y = max(y_tbl, y + 168.0)

    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "6", "Parts List (BOM)")
    y = draw_table(
        cr, MARGIN_L, y,
        [44.0, 122.0, 116.0, 44.0, CONTENT_W - 326.0],
        ["Ref", "Part", "Model / Catalog ID", "Qty", "Role in TraceLink R1"],
        [
            ["A1", "Raspberry Pi Pico W", "HW-006 (RP2040)", "1", "Main controller (IMU, screen, radio)"],
            ["U1", "LoRa 433 MHz Module", "HW-007 (SX1278)", "1", "Long-range team radio + antenna"],
            ["U2", "2.2\" SPI TFT Screen", "DNG-16724 (ILI9341)", "1", "320×240 map trail & sensor HUD"],
            ["U3", "6-Axis Motion Sensor", "HW-015 (MPU-6050)", "1", "Movement backtracking & impact detect"],
            ["U4", "Smoke / Gas Sensor", "HW-016 (MQ-2)", "1", "Smoke & flammable gas sensing"],
            ["SW1", "Push-Button", "Tactile switch", "1", "Manual help / locate trigger (GP0)"],
            ["PWR", "Battery & Charger", "18650 + TP4056 + Boost", "1 set", "Portable off-grid power"],
            ["CASE", "3D-Printed Enclosure", "cad/3d/beacon2.FCStd", "1", "Protective shell + belt/gear clamp"],
        ],
        alignments=[Align.CENTER, Align.LEFT, Align.LEFT, Align.CENTER, Align.LEFT],
        mono_cols={0, 2, 3},
        bold_cols={1},
        font_size=7.9,
        pad_x=4.5,
        pad_y=4.0,
        after_gap=14.0,
    )
    draw_chrome(cr, 8, total_pages, "5. Enclosure & Parts List")


def generate_pdf() -> None:
    DOCS_DIR.mkdir(parents=True, exist_ok=True)
    surface = cairo.PDFSurface(str(OUTPUT_PDF), PAGE_W, PAGE_H)
    surface.set_metadata(cairo.PDF_METADATA_TITLE, DOC_META["title"])
    surface.set_metadata(cairo.PDF_METADATA_AUTHOR, DOC_META["org"])
    surface.set_metadata(cairo.PDF_METADATA_SUBJECT, DOC_META["subtitle"])
    cr = cairo.Context(surface)

    builders = [
        build_page_1,
        build_page_2,
        build_page_3,
        build_page_4,
        build_page_5,
        build_page_6,
        build_page_7,
        build_page_8,
    ]
    total_pages = len(builders)
    for idx, builder in enumerate(builders):
        builder(cr, total_pages)
        if idx < total_pages - 1:
            cr.show_page()

    surface.finish()
    print(f"Generated {OUTPUT_PDF} ({total_pages} pages)")


if __name__ == "__main__":
    generate_pdf()
