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
    "title": "TraceLink R1 — Dokumentacja Techniczna",
    "subtitle": "Ręczny lokalizator ratownika, zapis ścieżki powrotnej i łącze czujników LoRa",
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
        "Zasilanie: USB VBUS (5 V) lub Bateria VSYS (1,8–5,5 V)  →  3V3_OUT (Pin 36, maks. 300 mA)",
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
        "RP2040 Dual-Core @ 133 MHz\n264 KB SRAM · 2 MB Flash\nModuł Wi-Fi (CYW43439)\n\n"
        "Śledzi trasę ruchu, odczytuje\nczujniki, steruje ekranem i radiem",
        mcu_w - 12, color=C_TEXT, size_pt=6.8, align=Align.CENTER, line_spacing=1.20
    )

    draw_arrow(cr, x + w / 2.0, pwr_y + pwr_h, x + w / 2.0, mcu_y, color=C_BLACK, lw=0.8)

    bw, bh = 128.0, 34.0
    lx = x + 12.0
    left_nodes = [
        ("Czujnik ruchu MPU-6050", "Ślad i uderzenia · I2C0 (GP4/5)", True),
        ("Czujnik gazu/dymu MQ-2", "Zagrożenie pow. · ADC1 (GP27)", False),
        ("Przycisk alarmowy SW1", "Ręczne SOS · GP0 do GND", False),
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
        ("Radio LoRa SX1278 (433 MHz)", "Łączność · SPI0 (GP16–21)", True, False),
        ("Ekran TFT 2,2\" (ILI9341)", "Mapa i HUD · SPI1 (GP9–14)", False, False),
        ("Wolne piny (rozbudowa)", "GP1–3, GP6–8, GP15, GP22, ADC0/2", True, True),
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
        "Rysunek 1.1: Bloki sprzętowe TraceLink R1 i połączenia z Raspberry Pi Pico W.",
        w - 16, color=C_MUTED, size_pt=7.5, align=Align.CENTER
    )
    return y + h + 10.0


def draw_register_frame(cr: cairo.Context, x: float, y: float, w: float) -> float:
    inner_x = x + 10.0
    inner_w = w - 20.0
    col_w = inner_w / 3.0

    bit_labels = ["Bajt 0  (Bity 23..16)", "Bajt 1  (Bity 15..8)", "Bajt 2  (Bity 7..0)"]
    for i, bl in enumerate(bit_labels):
        draw_text(
            cr, inner_x + i * col_w, y, bl, col_w,
            color=C_MUTED, font_family=FONT_MONO, size_pt=7.2, align=Align.CENTER
        )

    box_y = y + 13.0
    box_h = 34.0
    fields = [
        ("signal_type", "uint8 (0x01 .. 0x03)", C_HDR_BG),
        ("device_id [starszy]", "int16 MSB (Big-Endian)", C_WHITE),
        ("device_id [młodszy]", "int16 LSB (Big-Endian)", C_WHITE),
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
        "Rysunek 4.1: Układ 3-bajtowej ramki LoRa (bhl::SosPacket w src/include/lora.hpp).",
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
    """Strona 1: Okładka i diagram systemu."""
    fill_rect(cr, MARGIN_L, 20.0 * MM, 34.0, 3.5, C_ACCENT)
    draw_text(
        cr, MARGIN_L, 24.5 * MM,
        "BEST HACKING LEAGUE  ·  DOKUMENTACJA SPRZĘTOWA",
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
        "<b>TraceLink R1</b> to autonomiczne urządzenie ręczne przenoszone przez ratowników działających bez dostępu "
        "do sieci 230 V, zasięgu komórkowego ani GPS — m.in. w zadymionych budynkach, tunelach czy po zawaleniach. "
        "Rejestruje przebytą trasę od punktu wejścia na kolorowym ekranie TFT, umożliwiając bezpieczny powrót po własnym "
        "śladzie, monitoruje lokalne stężenie gazów i wstrząsy oraz przesyła alarmy SOS pomiędzy ratownikami przez radio LoRa 433 MHz."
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
        ["Model", "ID dokumentu", "Data", "Główne podzespoły"],
        [[DOC_META["part_number"], DOC_META["doc_id"], DOC_META["date"], "Pico W + SX1278 + ILI9341 + MPU-6050"]],
        mono_cols={1, 2},
        bold_cols={0},
        font_size=8.0,
        pad_y=3.8,
    )
    draw_text(
        cr, MARGIN_L, PAGE_H - 34.0 * MM,
        "Uwaga: Dokumentacja prototypu obejmująca aktualną konfigurację Pico W, schemat elektryczny KiCad, "
        "sterowniki firmware C++ oraz model obudowy 3D FreeCAD (cad/3d/beacon2.FCStd).",
        CONTENT_W, color=C_MUTED, size_pt=7.8, line_spacing=1.24
    )
    draw_chrome(cr, 1, total_pages, "")


def build_page_2(cr: cairo.Context, total_pages: int) -> None:
    """Strona 2: Spis treści i ogólny opis działania."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "Spis treści", "Zawartość dokumentacji")

    toc_rows = [
        ["1", "Opis projektu — działanie TraceLink R1 i podzespoły", "2"],
        ["2", "Schemat elektryczny, uwagi i tabele wyprowadzeń", "3 – 5"],
        ["3", "Limity zasilania i konfiguracja magistral", "6"],
        ["4", "Zapis trasy powrotnej i protokół radiowy LoRa", "7"],
        ["5 – 6", "Dokumentacja mechaniczna 3D i spis części (BOM)", "8"],
        ["7", "Techniki wytwórcze, montaż i przebieg pracy w terenie", "9"],
    ]
    y = draw_table(
        cr, MARGIN_L, y,
        [46.0, CONTENT_W - 96.0, 50.0],
        ["Rozdz.", "Sekcja", "Strony"],
        toc_rows,
        alignments=[Align.CENTER, Align.LEFT, Align.RIGHT],
        mono_cols={0, 2},
        font_size=8.2,
        pad_y=3.2,
        after_gap=14.0,
    )

    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "1", "Opis projektu")
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "1.1  Zasada działania TraceLink R1")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Łączność bez infrastruktury:</b> Każdy ratownik nosi własną jednostkę. Radio LoRa 433 MHz łączy zespół bezpośrednio bez Wi-Fi i stacji bazowych GSM, wyświetlając ID nadawcy, siłę sygnału (RSSI/SNR) i typ alarmu.",
            "<b>Powrót po śladzie (Backtracking):</b> Czujnik ruchu MPU-6050 śledzi przemieszczenie od punktu wejścia (0,0) i rysuje na żywo cyjanową ścieżkę na ekranie 320×240, automatycznie skalując widok tak, by droga wyjścia zawsze była widoczna.",
            "<b>Wykrywanie zagrożeń:</b> Monitoruje poziom dymu i gazów palnych (MQ-2) oraz gwałtowne uderzenia lub upadki (MPU-6050), z polami HUD przygotowanymi pod temperaturę, wilgotność, ciśnienie i CO2.",
            "<b>Współpraca między platformami:</b> Wysyła zwięzłe alarmy i statusy w paśmie 433 MHz LoRa do innych modułów TraceLink R1 oraz kompatybilnych jednostek ratowniczych na ESP32.",
        ],
        size_pt=8.5,
        gap=3.8,
    )

    y += 4.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "1.2  Mapa sprzętu i oprogramowania")
    draw_table(
        cr, MARGIN_L, y,
        [76.0, 124.0, 68.0, 146.0, CONTENT_W - 414.0],
        ["Element", "Moduł / Układ", "Magistrala", "Plik w repozytorium", "Status"],
        [
            ["Kontroler", "Raspberry Pi Pico W", "—", "src/source/main.cpp", "Działa"],
            ["Radio LoRa", "SX1278 (433 MHz)", "SPI0", "src/include/lora.hpp", "Działa"],
            ["Ekran TFT", "ILI9341 2,2\"", "SPI1", "src/include/display_driver.hpp", "Działa"],
            ["Czujnik ruchu", "MPU-6050 (6-osiowy)", "I2C0", "src/include/mpu6050_driver.hpp", "Działa"],
            ["Czujnik gazu", "MQ-2 Analogowy", "ADC1", "src/source/main.cpp", "Sprawdź 5V"],
            ["Przycisk SOS", "Mikroswitch SW1", "GP0", "src/source/main.cpp", "Podłączony"],
            ["Węzeł ESP32", "ESP32 + LCD 16×2", "LoRa", "esp32-mockup/main.py", "Działa"],
            ["Obudowa", "Druk 3D (PLA / PETG)", "—", "cad/3d/beacon2.FCStd", "Model 3D"],
        ],
        mono_cols={2, 3},
        bold_cols={0},
        font_size=7.8,
        pad_x=4.5,
        pad_y=3.1,
    )
    draw_chrome(cr, 2, total_pages, "1. Opis projektu")


def build_page_3(cr: cairo.Context, total_pages: int) -> None:
    """Strona 3: Schemat elektryczny i uwagi montażowe."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "2", "Schemat i wyprowadzenia")
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.1  Schemat elektryczny prototypu")

    if SCHEMATIC_PATH.exists():
        y = draw_image_surface(
            cr, MARGIN_L, y, CONTENT_W, 292.0,
            cairo.ImageSurface.create_from_png(str(SCHEMATIC_PATH)),
            "Rysunek 2.1: Aktualny schemat KiCad — Pico W (A1), LoRa SX1278, ekran ILI9341, MPU-6050, MQ-2 oraz SW1."
        )
    else:
        y = draw_note(cr, MARGIN_L, y, CONTENT_W, "UWAGA", f"Brak pliku schematu: {escape(str(SCHEMATIC_PATH))}")

    y = draw_section_title(cr, MARGIN_L, y + 2.0, CONTENT_W, "2.2  Ważne uwagi przed uruchomieniem")
    y = draw_note(
        cr, MARGIN_L, y, CONTENT_W,
        "SPRAWDŹ PRZED PODŁĄCZENIEM ZASILANIA",
        "1) <b>Zasilanie czujnika gazu MQ-2:</b> Rysunek 2.1 łączy VCC MQ-2 do linii 3V3, jednak grzałka MQ-2 wymaga zazwyczaj <b>5 V</b> (~150 mA). Przy zasilaniu z 5 V (VBUS/VSYS lub przetwornica boost) zastosuj dzielnik rezystorowy na wyjściu AO, aby pin GP27 nie otrzymał więcej niż 3,3 V.\n"
        "2) <b>Podświetlenie ekranu (pin LED):</b> Na schemacie pin LED podłączono na stałe do 3V3. Sterownik <tt>display_driver.hpp</tt> domyślnie obsługuje <b>GP13 (Pin 17)</b> do programowego sterowania jasnością.",
        is_warning=True,
    )
    draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Zarezerwowane piny Wi-Fi:</b> W Raspberry Pi Pico W piny <tt>GP23</tt>, <tt>GP24</tt>, <tt>GP25</tt> oraz <tt>GP29</tt> należą do układu radiowego CYW43439. Nie należy nic do nich podłączać.",
            "<b>Wolne piny pod rozbudowę:</b> <tt>GP1–GP3</tt>, <tt>GP6–GP8</tt>, <tt>GP15</tt>, <tt>GP22</tt>, <tt>GP26 (ADC0)</tt> oraz <tt>GP28 (ADC2)</tt> pozostają wolne (plus <tt>GP13</tt>, jeśli LED jest na stałe na 3V3).",
        ],
        size_pt=8.4,
        gap=3.5,
    )
    draw_chrome(cr, 3, total_pages, "2. Schemat i wyprowadzenia")


def build_page_4(cr: cairo.Context, total_pages: int) -> None:
    """Strona 4: Tabele wyprowadzeń — Radio LoRa i ekran TFT."""
    y = TOP_Y
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.3  Wyprowadzenia radia LoRa (SX1278 · 433 MHz · SPI0)")
    ht = draw_text(
        cr, MARGIN_L, y,
        "Połączenia modułu radiowego 433 MHz z magistralą SPI0 w logice 3,3 V (zgodne z src/include/lora.hpp).",
        CONTENT_W, color=C_TEXT, size_pt=8.4, line_spacing=1.22
    )
    y += ht + 8.0

    pin_cols = [88.0, 60.0, 106.0, 44.0, CONTENT_W - 298.0]
    pin_hdr = ["Pin modułu", "Pin Pico", "Sygnał Pico", "Kier.", "Funkcja"]
    pin_align = [Align.LEFT, Align.CENTER, Align.LEFT, Align.CENTER, Align.LEFT]

    lora_rows = [
        ["1  VCC (3V3)", "Pin 36", "3V3_OUT", "Zasil.", "Zasilanie 3,3 V (nie podłączać 5 V!)"],
        ["2  MISO", "Pin 21", "GP16 (SPI0 RX)", "We", "Dane z układu LoRa do Pico"],
        ["3  NSS (CS)", "Pin 22", "GP17 (SPI0 CSn)", "Wy", "Wybór układu (stan niski podczas transmisji)"],
        ["4  SCK", "Pin 24", "GP18 (SPI0 SCK)", "Wy", "Zegar magistrali SPI (4,0 MHz)"],
        ["5  MOSI", "Pin 25", "GP19 (SPI0 TX)", "Wy", "Dane z Pico do układu LoRa"],
        ["6  RST", "Pin 26", "GP20 (GPIO)", "Wy", "Reset sprzętowy (aktywny stan niski)"],
        ["7  DIO0", "Pin 27", "GP21 (IRQ)", "We", "Przerwanie narastające po TX/RX"],
        ["8  GND", "Pin 38", "GND", "Masa", "Wspólna masa (dowolny pin GND Pico)"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, lora_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=4.2, after_gap=18.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.4  Wyprowadzenia ekranu TFT (ILI9341 2,2\" · SPI1)")
    ht = draw_text(
        cr, MARGIN_L, y,
        "Połączenia kolorowego wyświetlacza 320×240 z magistralą SPI1 z DMA (zgodne z src/include/display_driver.hpp).",
        CONTENT_W, color=C_TEXT, size_pt=8.4, line_spacing=1.22
    )
    y += ht + 8.0

    lcd_rows = [
        ["1  VCC (3V3)", "Pin 36", "3V3_OUT", "Zasil.", "Zasilanie logiki ekranu 3,3 V"],
        ["2  SDO / MISO", "—", "Niepodłączony", "—", "Nieużywany (sterownik tylko zapisuje)"],
        ["3  CS", "Pin 12", "GP9 (SPI1 CSn)", "Wy", "Wybór wyświetlacza (stan niski)"],
        ["4  SCK", "Pin 14", "GP10 (SPI1 SCK)", "Wy", "Zegar SPI (10–12,5 MHz)"],
        ["5  SDI / MOSI", "Pin 15", "GP11 (SPI1 TX)", "Wy", "Dane pikseli i komend (obsługa DMA)"],
        ["6  DC / RS", "Pin 16", "GP12 (GPIO)", "Wy", "Niski = komenda, Wysoki = piksele"],
        ["7  LED", "Pin 36*", "3V3_OUT / GP13*", "Zasil.", "3V3 na schemacie; GP13 (Pin 17) w kodzie"],
        ["8  RST", "Pin 19", "GP14 (GPIO)", "Wy", "Reset sprzętowy ekranu (stan niski)"],
        ["9  GND", "Pin 38", "GND", "Masa", "Wspólna masa układu"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, lcd_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=4.2, after_gap=12.0,
    )

    draw_note(
        cr, MARGIN_L, y, CONTENT_W,
        "WSKAZÓWKA MONTAŻOWA",
        "Przewody magistrali SPI1 ekranu na płytce stykowej powinny być krótkie (poniżej ~15 cm), aby utrzymać stabilne "
        "transfery pikseli przy 10–12,5 MHz. Wszystkie piny GND w Pico (3, 8, 13, 18, 23, 28, 38) są połączone wewnętrznie."
    )
    draw_chrome(cr, 4, total_pages, "2. Schemat i wyprowadzenia")


def build_page_5(cr: cairo.Context, total_pages: int) -> None:
    """Strona 5: Tabele wyprowadzeń — Czujniki, przycisk i mapa pinów."""
    y = TOP_Y
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.5  Wyprowadzenia czujnika ruchu (MPU-6050 · I2C0)")
    ht = draw_text(
        cr, MARGIN_L, y,
        "Mierzy obrót i przyspieszenia do zapisu trasy oraz wykrywania upadków (adres I2C 0x68 przy AD0=GND).",
        CONTENT_W, color=C_TEXT, size_pt=8.4, line_spacing=1.22
    )
    y += ht + 8.0

    pin_cols = [88.0, 60.0, 106.0, 44.0, CONTENT_W - 298.0]
    pin_hdr = ["Pin modułu", "Pin Pico", "Sygnał Pico", "Kier.", "Funkcja"]
    pin_align = [Align.LEFT, Align.CENTER, Align.LEFT, Align.CENTER, Align.LEFT]

    imu_rows = [
        ["1  VCC", "Pin 36", "3V3_OUT", "Zasil.", "Zasilanie czujnika 3,3 V"],
        ["2  SDA", "Pin 6", "GP4 (I2C0 SDA)", "We/Wy", "Linia danych I2C (400 kHz, pull-up)"],
        ["3  SCL", "Pin 7", "GP5 (I2C0 SCL)", "Wy", "Linia zegara I2C (400 kHz, pull-up)"],
        ["4  GND", "Pin 3", "GND", "Masa", "Wspólna masa (AD0 do GND -> adres 0x68)"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, imu_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=4.0, after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.6  Czujnik gazu (MQ-2) i przycisk alarmowy (SW1)")
    sensor_rows = [
        ("GROUP", "Czujnik dymu i gazów palnych MQ-2 (ADC1)"),
        ["1  VCC", "Pin 36*", "3V3_OUT*", "Zasil.", "3V3 na schemacie (zalecane 5 V dla grzałki)"],
        ["2  AO", "Pin 32", "GP27 (ADC1)", "We", "Wyjście analogowe (maks. 0..3,3 V!)"],
        ["3  DO", "—", "Niepodłączony", "—", "Nieużywane wyjście progowe cyfrowe"],
        ["4  GND", "Pin 3", "GND", "Masa", "Wspólna masa"],
        ("GROUP", "Przycisk ręcznego alarmu SOS (SW1)"),
        ["Styk A", "Pin 1", "GP0 (GPIO)", "We", "Wewnętrzny pull-up; stan niski po wciśnięciu"],
        ["Styk B", "Pin 3", "GND", "Masa", "Powrót masy przycisku"],
    ]
    y = draw_table(
        cr, MARGIN_L, y, pin_cols, pin_hdr, sensor_rows,
        alignments=pin_align, mono_cols={1, 2}, bold_cols={0},
        font_size=8.1, pad_x=5.0, pad_y=3.8, after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "2.7  Podsumowanie użytych pinów Pico W")
    summary_rows = [
        ["GP0", "Pin 1", "Przycisk SW1", "Ręczny sygnał SOS (aktywny stan niski)"],
        ["GP4 – GP5", "Piny 6 – 7", "I2C0 (MPU-6050)", "Tryb Fast 400 kHz (awaryjnie 100 kHz)"],
        ["GP9–12, GP14", "12, 14–16, 19", "SPI1 (TFT ILI9341)", "CS, SCK, MOSI, DC oraz RST ekranu"],
        ["GP13", "Pin 17", "Podświetlenie (opc.)", "Obsługiwane w display_driver.hpp (3V3 na schem.)"],
        ["GP16 – GP21", "21, 22, 24–27", "SPI0 (LoRa SX1278)", "MISO, NSS, SCK, MOSI, RST, DIO0"],
        ["GP27", "Pin 32", "ADC1 (MQ-2 AO)", "12-bitowe próbkowanie dymu i gazu"],
        ["GP1–3, 6–8, 15, 22, 26, 28", "Różne", "Wolne GPIO", "Pod BME280, CO2, GPS lub buzzer"],
        ["GP23, 24, 25, 29", "Wewnętrzne", "Zajęte (Wi-Fi)", "Układ CYW43439 — nie używać zewnętrznie"],
    ]
    draw_table(
        cr, MARGIN_L, y,
        [108.0, 88.0, 102.0, CONTENT_W - 298.0],
        ["GPIO", "Piny Pico", "Przypisanie", "Uwagi"],
        summary_rows,
        mono_cols={0, 1},
        bold_cols={2},
        font_size=7.6,
        pad_x=4.5,
        pad_y=3.0,
    )
    draw_chrome(cr, 5, total_pages, "2. Schemat i wyprowadzenia")


def build_page_6(cr: cairo.Context, total_pages: int) -> None:
    """Strona 6: Zasilanie i konfiguracja magistral."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "3", "Zasilanie i magistrale")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "3.1  Szyny zasilania i limity elektryczne")
    y = draw_table(
        cr, MARGIN_L, y,
        [124.0, 96.0, 84.0, CONTENT_W - 304.0],
        ["Szyna / Sygnał", "Pin Pico", "Dopuszczalny zakres", "Uwagi"],
        [
            ["Zasilanie USB (VBUS)", "Pin 40", "4,5 – 5,5 V", "5 V z portu USB podczas testów / ładowania"],
            ["Bateria / Sys (VSYS)", "Pin 39", "1,8 – 5,5 V", "Zasila wbudowaną przetwornicę 3,3 V Pico"],
            ["Wyjście 3,3 V (3V3_OUT)", "Pin 36", "3,3 V · maks. 300 mA", "Zasila moduł LoRa, ekran TFT oraz IMU"],
            ["Piny GPIO / ADC", "GP0 .. GP28", "0 – 3,3 V (3,63 maks.)", "Nigdy nie podawać 5 V bezpośrednio na GPIO"],
            ["Moc nadawania LoRa", "SX1278 PA_BOOST", "+14 dBm (do +20)", "Konfigurowane w bhl::LoRaConfig"],
        ],
        mono_cols={1, 2},
        bold_cols={0},
        font_size=7.9,
        pad_x=4.5,
        pad_y=3.4,
        after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "3.2  Prędkości magistral i adresy w firmware")
    y = draw_table(
        cr, MARGIN_L, y,
        [62.0, 92.0, 94.0, 76.0, CONTENT_W - 324.0],
        ["Magistrala", "Urządzenie", "Prędkość", "Tryb / Adres", "Zachowanie sterownika"],
        [
            ["SPI0", "LoRa SX1278", "4,0 MHz", "SPI Tryb 0", "Programowy CS na GP17, przerwanie DIO0 na GP21"],
            ["SPI1", "TFT ILI9341", "12,5 MHz", "Tryb 0 (16-bit)", "Transfery paskowe DMA (podwójne buforowanie)"],
            ["I2C0", "IMU MPU-6050", "400 kHz (100 fb)", "0x68 (AD0=GND)", "Auto-odzyskiwanie magistrali + odczyt 500 Hz"],
            ["ADC1", "MQ-2 AO", "12-bit SAR", "Single-ended", "Surowy odczyt 0..4095 na GP27 (0..3,3 V)"],
            ["GPIO0", "Przycisk SW1", "Wejście cyfr.", "Pull-up", "Stan niski po naciśnięciu przez ratownika"],
        ],
        mono_cols={0, 2, 3},
        bold_cols={1},
        font_size=7.8,
        pad_x=4.5,
        pad_y=3.4,
        after_gap=14.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "3.3  Bilans mocy i zasilanie bateryjne")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Główne odbiorniki energii:</b> Podświetlenie ekranu 2,2\", grzałka czujnika gazu MQ-2 (~150 mA przy 5 V) oraz impulsy nadawania LoRa odpowiadają za większość poboru prądu.",
            "<b>Limit 3V3_OUT:</b> Wbudowany stabilizator Pico W dostarcza do <b>300 mA</b> dla modułów zewnętrznych. Oddzielenie grzałki MQ-2 na szynę 5 V / VSYS chroni czułe zasilanie radia LoRa i IMU.",
            "<b>Praca w terenie (Off-Grid):</b> Układ przystosowany jest do zasilania z ogniwa Li-Ion 18650 (3500 mAh) z ładowarką TP4056 i przetwornicą boost, lub z powerbanku USB podczas testów.",
        ],
        size_pt=8.4,
        gap=4.0,
    )
    draw_chrome(cr, 6, total_pages, "3. Zasilanie i magistrale")


def build_page_7(cr: cairo.Context, total_pages: int) -> None:
    """Strona 7: Zapis ścieżki powrotnej i protokół radiowy LoRa."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "4", "Śledzenie i łączność LoRa")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "4.1  Jak działa zapis trasy i interfejs HUD")
    blocks = [
        ("Punkt wejścia i ścieżka okruszków:", "Po kalibracji przy wejściu urządzenie wyznacza początek układu (0, 0) dwoma okręgami na mapie 320×240. Podczas marszu MPU-6050 całkuje orientację i rysuje ciągłą cyjanową linię. W miarę oddalania się mapa automatycznie oddala widok, aby cała trasa powrotna pozostała w kadrze."),
        ("Górny pasek (Status i środowisko):", "Pokazuje stan systemu (<tt>BOOT</tt>, <tt>CAL</tt>, <tt>READY</tt>, <tt>WAIT</tt>) oraz 5 pól telemetrycznych: temperaturę, wilgotność, ciśnienie, CO2 i stężenie gazu."),
        ("Dolny pasek (Radio i dystans):", "Lewa kapsuła prezentuje status LoRa oraz przychodzące alarmy z ID nadawcy i siłą sygnału (<tt>RX:SOS_GAS #1234 -72dBm</tt>). Prawa podaje aktualne zbliżenie (<tt>Z</tt>) oraz odległość w linii prostej od wyjścia (<tt>D</tt> w metrach)."),
        ("Identyfikator urządzenia:", "Każdy węzeł generuje powtarzalny 16-bitowy <tt>device_id</tt> (1000..9999) z unikalnego numeru pamięci flash Pico."),
    ]
    for head, body in blocks:
        h = draw_text(
            cr, MARGIN_L, y, f"<b>{escape(head)}</b> {body}", CONTENT_W,
            color=C_TEXT, size_pt=8.1, line_spacing=1.18, is_markup=True
        )
        y += h + 3.0

    y += 1.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "4.2  Parametry radia LoRa (SX1278)")
    y = draw_table(
        cr, MARGIN_L, y,
        [118.0, 108.0, 96.0, CONTENT_W - 322.0],
        ["Parametr", "Pole konfiguracji", "Wartość", "Uzasadnienie doboru"],
        [
            ["Częstotliwość", "frequency_hz", "433.000 MHz", "Zgodna z modułami SX1278 433 MHz i antenami"],
            ["Spreading Factor", "spreading_factor", "SF7", "Krótki czas pakietu i dobra penetracja budynków"],
            ["Szerokość pasma", "bandwidth", "125 kHz", "Standardowy wąskopasmowy kanał LoRa"],
            ["Kodowanie korekcyjne", "coding_rate", "4/5", "Lekka korekcja błędów transmisji"],
            ["Słowo synchronizacji", "sync_word", "0x12", "Prywatna sieć zespołu (ignoruje ruch LoRaWAN)"],
            ["Preambuła / CRC", "preamble_length", "8 sym · CRC ON", "Automatyczne odrzucanie uszkodzonych ramek"],
            ["Moc nadawcza", "tx_power_dbm", "+14 dBm", "Wyjście PA_BOOST (możliwość zwiększenia do +20)"],
            ["Zgodność ESP32", "esp32-mockup/config.py", "Te same parametry", "Przetestowano z jednostką ESP32 MicroPython"],
        ],
        mono_cols={1, 2},
        bold_cols={0},
        font_size=7.6,
        pad_x=4.5,
        pad_y=2.2,
        after_gap=7.0,
    )

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "4.3  Format ramki radiowej (bhl::SosPacket)")
    y = draw_register_frame(cr, MARGIN_L, y, CONTENT_W)

    y = draw_table(
        cr, MARGIN_L, y,
        [44.0, 148.0, 118.0, CONTENT_W - 310.0],
        ["Bajt 0", "Nazwa w kodzie", "Wyzwalacz", "Znaczenie"],
        [
            ["0x01", "SignalType::kSosManual", "Przycisk SW1 / [m]", "Ratownik ręcznie wezwał pomoc / lokalizację"],
            ["0x02", "SignalType::kSosKinetic", "MPU-6050 / [k]", "Silne uderzenie, upadek lub wstrząs zawalenia"],
            ["0x03", "SignalType::kSosGas", "MQ-2 / [g]", "Przekroczony próg dymu lub gazu palnego"],
        ],
        mono_cols={0, 1},
        font_size=7.8,
        pad_x=4.5,
        pad_y=2.6,
        after_gap=7.0,
    )
    draw_text(
        cr, MARGIN_L, y,
        "Uwaga: W pliku src/source/main.cpp flaga kEnableLora = true włącza obsługę radia przy starcie. "
        "Kolejna rewizja rozszerzy ramkę o pełną telemetrię środowiskową.",
        CONTENT_W, color=C_MUTED, size_pt=7.7, line_spacing=1.22
    )
    draw_chrome(cr, 7, total_pages, "4. Śledzenie i łączność LoRa")


def build_page_8(cr: cairo.Context, total_pages: int) -> None:
    """Strona 8: Dokumentacja mechaniczna (FreeCAD) i spis części (BOM)."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "5", "Obudowa i spis części")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "5.1  Dokumentacja mechaniczna 3D (cad/3d/beacon2.FCStd)")

    cad_surf = load_cad_thumbnail()
    if cad_surf is not None:
        table_w = CONTENT_W - 146.0
        img_x = MARGIN_L + table_w + 12.0
        img_w = 134.0
        draw_image_surface(
            cr, img_x, y, img_w, 140.0, cad_surf,
            "Rysunek 5.1: Podgląd modelu FreeCAD."
        )
    else:
        table_w = CONTENT_W

    cad_rows = [
        ["Szerokość (X)", "80,0 mm", "Szerokość głównego korpusu"],
        ["Wysokość (Z)", "120,0 mm", "Wysokość korpusu (126 mm z klipsem)"],
        ["Głębokość (Y)", "30,0 mm", "33,0 mm łącznie z tylnym zaczepem"],
        ["Ścianka / Faza", "2 mm / R5", "Druk FDM z filamentu PLA / PETG"],
        ["Otwory przednie", "3 otwory", "Okno TFT, przycisk SW1, wentylacja gazu"],
        ["Góra i tył", "2 elementy", "Przepust anteny + klips na pas/uprząż"],
    ]
    y_tbl = draw_table(
        cr, MARGIN_L, y,
        [96.0, 76.0, table_w - 172.0],
        ["Cecha", "Wymiar", "Szczegóły (z modelu CAD)"],
        cad_rows,
        mono_cols={1},
        bold_cols={0},
        font_size=7.7,
        pad_x=4.5,
        pad_y=3.2,
        after_gap=16.0,
    )
    y = max(y_tbl, y + 168.0)

    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "6", "Spis wykorzystanych części (BOM)")
    y = draw_table(
        cr, MARGIN_L, y,
        [44.0, 122.0, 116.0, 44.0, CONTENT_W - 326.0],
        ["Ozn.", "Element", "Model / ID katalogowe", "Ilość", "Rola w TraceLink R1"],
        [
            ["A1", "Raspberry Pi Pico W", "HW-006 (RP2040)", "1", "Główny mikrokontroler (IMU, ekran, radio)"],
            ["U1", "Moduł LoRa 433 MHz", "HW-007 (SX1278)", "1", "Łączność zespołowa + antena 433 MHz"],
            ["U2", "Ekran SPI TFT 2,2\"", "DNG-16724 (ILI9341)", "1", "Mapa trasy 320×240 i interfejs HUD"],
            ["U3", "Czujnik ruchu 6-osiowy", "HW-015 (MPU-6050)", "1", "Zapis ścieżki powrotnej i wykrywanie upadku"],
            ["U4", "Czujnik dymu i gazu", "HW-016 (MQ-2)", "1", "Detekcja dymu i gazów łatwopalnych"],
            ["SW1", "Przycisk alarmowy", "Mikroswitch", "1", "Ręczny wyzwalacz SOS / lokalizacji (GP0)"],
            ["PWR", "Zasilanie bateryjne", "18650 + TP4056 + Boost", "1 kpl.", "Przenośne zasilanie bez sieci 230 V"],
            ["CASE", "Obudowa z druku 3D", "PLA / PETG (beacon2)", "1", "Obudowa ochronna FDM + klips na uprząż"],
            ["BB1", "Płytka stykowa", "Breadboard", "1", "Główna płytka prototypowa i szyny zasilania"],
            ["WIRE", "Przewody i złącza", "2,54 mm M-M / M-F", "1 kpl.", "Połączenia magistral (SPI / I2C / ADC)"],
        ],
        alignments=[Align.CENTER, Align.LEFT, Align.LEFT, Align.CENTER, Align.LEFT],
        mono_cols={0, 2, 3},
        bold_cols={1},
        font_size=7.8,
        pad_x=4.5,
        pad_y=3.1,
        after_gap=8.0,
    )
    draw_chrome(cr, 8, total_pages, "5–6. Obudowa i spis części")


def build_page_9(cr: cairo.Context, total_pages: int) -> None:
    """Strona 9: Techniki wytwórcze, montaż i przebieg pracy w terenie."""
    y = TOP_Y
    y = draw_chapter_title(cr, MARGIN_L, y, CONTENT_W, "7", "Techniki wytwórcze i obsługa")

    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "7.1  Wykonanie mechaniczne (druk 3D z PLA / PETG)")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Modelowanie CAD:</b> Obudowę zaprojektowano parametrycznie w programie FreeCAD (<tt>cad/3d/beacon2.FCStd</tt>) z wycięciami pod ekran TFT 2,2\", przycisk SW1, wentylację czujnika gazu oraz otwór na antenę 433 MHz.",
            "<b>Technologia druku FDM:</b> Obudowa została wydrukowana w technologii FDM z filamentu <b>PLA lub PETG</b> (ścianki 2 mm, zaokrąglenia R5). PETG zapewnia wyższą odporność termiczną i udarową, natomiast PLA pozwala na szybkie prototypowanie dopasowania.",
            "<b>Ergonomia i mocowanie:</b> Zintegrowany tylny klips (zwiększający głębokość z 30 mm do 33 mm) pozwala przypiąć urządzenie do kurtki strażackiej, uprzęży lub pasa bez zasłaniania ekranu i przycisku SOS.",
        ],
        size_pt=8.3,
        gap=3.5,
    )

    y += 2.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "7.2  Montaż elektroniczny i połączenia")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Projekt schematu:</b> Topologię połączeń opracowano w programie KiCad (<tt>docs/schematic_pinout.png</tt>), rozdzielając magistrale SPI0 (LoRa), SPI1 (TFT), I2C0 (IMU) oraz ADC1 (gaz).",
            "<b>Integracja na płytce stykowej (Breadboard):</b> Podzespoły osadzono na bezlutowej <b>płytce stykowej</b> i połączono listwami goldpin 2,54 mm oraz krótkimi przewodami połączeniowymi. Krótkie linie SPI1 (&lt; 15 cm) zapewniają stabilny transfer DMA przy 10–12,5 MHz.",
            "<b>Separacja zasilania:</b> Szyna 3,3 V (<tt>3V3_OUT</tt>, maks. 300 mA) zasila logikę, radio i IMU, natomiast grzałkę MQ-2 należy zasilać z oddzielnej linii 5 V / VSYS z zabezpieczeniem napięcia na <tt>GP27</tt>.",
        ],
        size_pt=8.3,
        gap=3.5,
    )

    y += 2.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "7.3  Oprogramowanie i weryfikacja międzyplatformowa")
    y = draw_bullets(
        cr, MARGIN_L, y, CONTENT_W,
        [
            "<b>Stos C++ (Pico SDK):</b> Firmware zbudowano w C++20 z użyciem Raspberry Pi Pico SDK i CMake (<tt>arm-none-eabi-gcc</tt>), łącząc odświeżanie ekranu przez DMA, próbkowanie IMU 500 Hz oraz obsługę przerwań <tt>DIO0</tt> radia SX1278.",
            "<b>Testy i interoperacyjność:</b> Poprawność sterowników potwierdzono testami jednostkowymi (<tt>tests/</tt>) oraz rzeczywistą wymianą ramek 433 MHz z węzłem ESP32 w MicroPythonie (<tt>esp32-mockup/main.py</tt>).",
        ],
        size_pt=8.3,
        gap=3.5,
    )

    y += 4.0
    y = draw_section_title(cr, MARGIN_L, y, CONTENT_W, "7.4  Przebieg użycia urządzenia w akcji ratowniczej")
    y = draw_table(
        cr, MARGIN_L, y,
        [44.0, 118.0, CONTENT_W - 162.0],
        ["Krok", "Faza", "Działanie urządzenia i ratownika"],
        [
            ["1", "Kalibracja na wejściu", "Włączenie przed wejściem; kalibracja dryftu żyroskopu i zapis punktu (0,0)."],
            ["2", "Marsz i monitoring", "MPU-6050 rysuje na bieżąco ścieżkę powrotną; MQ-2 i IMU monitorują zagrożenia."],
            ["3", "Alarm SOS LoRa", "Przycisk SW1, upadek lub wykrycie dymu/gazu wysyła 3-bajtowy pakiet LoRa z ID i RSSI."],
            ["4", "Powrót do wyjścia", "W zerowej widoczności ratownik wraca wzdłuż cyjanowego śladu do punktu (0,0)."],
        ],
        alignments=[Align.CENTER, Align.LEFT, Align.LEFT],
        mono_cols={0},
        bold_cols={1},
        font_size=7.9,
        pad_x=4.5,
        pad_y=3.4,
        after_gap=6.0,
    )
    draw_chrome(cr, 9, total_pages, "7. Techniki wytwórcze i obsługa")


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
        build_page_9,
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
