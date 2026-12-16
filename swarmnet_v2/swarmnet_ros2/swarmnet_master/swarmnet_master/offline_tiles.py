"""Pure-Python grid-only PNG tile renderer for SwarmNet v2 offline Leaflet fallback."""

from __future__ import annotations

from functools import lru_cache
import struct
import zlib

TILE_SIZE = 256
_BG_RGB = (11, 17, 32)       # #0b1120
_SUBGRID_RGB = (22, 34, 54)  # #162236
_BORDER_RGB = (38, 56, 84)   # #263854
_ACCENT_RGB = (34, 211, 238) # #22d3ee
_LABEL_RGB = (100, 116, 139) # #64748b

# 3x5 bitmap glyphs for compact pure-Python slippy coordinate watermark
_GLYPHS_3X5: dict[str, tuple[str, ...]] = {
    "0": ("111", "101", "101", "101", "111"),
    "1": ("010", "110", "010", "010", "111"),
    "2": ("111", "001", "111", "100", "111"),
    "3": ("111", "001", "111", "001", "111"),
    "4": ("101", "101", "111", "001", "001"),
    "5": ("111", "100", "111", "001", "111"),
    "6": ("111", "100", "111", "101", "111"),
    "7": ("111", "001", "001", "010", "010"),
    "8": ("111", "101", "111", "101", "111"),
    "9": ("111", "101", "111", "001", "111"),
    "/": ("001", "001", "010", "100", "100"),
    " ": ("000", "000", "000", "000", "000"),
    "G": ("111", "100", "101", "101", "111"),
    "R": ("110", "101", "110", "101", "101"),
    "I": ("111", "010", "010", "010", "111"),
    "D": ("110", "101", "101", "101", "110"),
}


def _png_chunk(tag: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(tag)
    crc = zlib.crc32(data, crc) & 0xFFFFFFFF
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)


def _draw_text_row_map(text: str, x0: int, y0: int) -> set[tuple[int, int]]:
    pts: set[tuple[int, int]] = set()
    cx = x0
    for ch in text:
        glyph = _GLYPHS_3X5.get(ch)
        if glyph is None:
            cx += 4
            continue
        for dy, row in enumerate(glyph):
            for dx, bit in enumerate(row):
                if bit == "1":
                    px, py = cx + dx, y0 + dy
                    if 0 <= px < TILE_SIZE and 0 <= py < TILE_SIZE:
                        pts.add((px, py))
        cx += 4
    return pts


@lru_cache(maxsize=512)
def render_offline_grid_tile_png(z: int, x: int, y: int) -> bytes:
    """Render a deterministic 256x256 RGB PNG grid tile for offline Leaflet viewing."""
    if not (0 <= z <= 22):
        raise ValueError(f"Tile zoom z out of bounds [0, 22]: {z}")
    max_idx = (1 << z) - 1
    if not (0 <= x <= max_idx and 0 <= y <= max_idx):
        raise ValueError(f"Tile coordinates ({z}, {x}, {y}) out of range [0, {max_idx}]")

    text_pts = _draw_text_row_map(f"GRID {z}/{x}/{y}", 10, 10)
    bg = bytes(_BG_RGB)
    sub = bytes(_SUBGRID_RGB)
    border = bytes(_BORDER_RGB)
    accent = bytes(_ACCENT_RGB)
    label = bytes(_LABEL_RGB)

    raw = bytearray()
    for py in range(TILE_SIZE):
        raw.append(0)  # filter type 0 (None)
        if py == 0:
            row = bytearray(border * TILE_SIZE)
        elif py % 64 == 0:
            row = bytearray(sub * TILE_SIZE)
        else:
            row = bytearray(bg * TILE_SIZE)
            row[0:3] = border
            for sx in (64, 128, 192):
                row[sx * 3 : sx * 3 + 3] = sub

        # Corner cyan tick
        if py < 6:
            row[0:3] = accent
        if py == 0:
            for ax in range(6):
                row[ax * 3 : ax * 3 + 3] = accent

        # Stamp coordinate watermark pixels on this scanline
        if 10 <= py < 15:
            for (lx, ly) in text_pts:
                if ly == py:
                    row[lx * 3 : lx * 3 + 3] = label

        raw.extend(row)

    ihdr = struct.pack(">IIBBBBB", TILE_SIZE, TILE_SIZE, 8, 2, 0, 0, 0)
    idat = zlib.compress(bytes(raw), level=6)
    return b"\x89PNG\r\n\x1a\n" + _png_chunk(b"IHDR", ihdr) + _png_chunk(b"IDAT", idat) + _png_chunk(b"IEND", b"")
