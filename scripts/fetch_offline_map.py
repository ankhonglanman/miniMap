"""Download and package a 100% offline MBTiles + fonts + sprites bundle for Làng Đại học."""

from __future__ import annotations

import gzip
import json
import math
import sqlite3
import urllib.parse
import urllib.request
from pathlib import Path

STYLE_URL = "https://tiles.openfreemap.org/styles/liberty"
PLANET_URL = "https://tiles.openfreemap.org/planet"
SPRITE_BASE = "https://tiles.openfreemap.org/sprites/ofm_f384/ofm"
FONT_BASE = "https://tiles.openfreemap.org/fonts"

# BBox with generous margin around Làng Đại học & Phúc Đạt Tower
MIN_LAT, MAX_LAT = 10.845, 10.910
MIN_LON, MAX_LON = 106.755, 106.835
MIN_ZOOM, MAX_ZOOM = 10, 14

FONT_STACKS = ("Noto Sans Regular", "Noto Sans Bold", "Noto Sans Italic")
GLYPH_RANGES = ("0-255", "256-511", "512-767", "768-1023", "7680-7935", "8192-8447")
SPRITE_SUFFIXES = (".json", ".png", "@2x.json", "@2x.png")


def fetch_bytes(url: str) -> bytes:
    """Fetch raw bytes from URL with explicit User-Agent."""
    req = urllib.request.Request(url, headers={"User-Agent": "LangDaiHocNav/1.0"})
    with urllib.request.urlopen(req, timeout=20) as resp:
        return resp.read()


def deg2tile(lat: float, lon: float, z: int) -> tuple[int, int]:
    """Convert WGS84 lat/lon to XYZ tile coordinates at zoom z."""
    lat_rad = math.radians(lat)
    n = 1 << z
    x = int((lon + 180.0) / 360.0 * n)
    y = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return x, y


def build_mbtiles(out_path: Path, tilejson: dict) -> int:
    """Download z10..14 vector tiles and write SQLite MBTiles 1.3 with TMS Y-flip."""
    if out_path.exists():
        out_path.unlink()

    tile_template = tilejson["tiles"][0]
    conn = sqlite3.connect(out_path)
    cur = conn.cursor()
    cur.execute("CREATE TABLE metadata (name TEXT, value TEXT)")
    cur.execute(
        "CREATE TABLE tiles (zoom_level INTEGER, tile_column INTEGER, tile_row INTEGER, tile_data BLOB)"
    )

    meta_rows = [
        ("name", "Lang Dai Hoc Offline"),
        ("format", "pbf"),
        ("minzoom", str(MIN_ZOOM)),
        ("maxzoom", str(MAX_ZOOM)),
        ("bounds", f"{MIN_LON},{MIN_LAT},{MAX_LON},{MAX_LAT}"),
        ("center", "106.794,10.879,13"),
        (
            "json",
            json.dumps(
                {"vector_layers": tilejson["vector_layers"]},
                ensure_ascii=False,
                separators=(",", ":"),
            ),
        ),
    ]
    cur.executemany("INSERT INTO metadata (name, value) VALUES (?, ?)", meta_rows)

    tile_count = 0
    for z in range(MIN_ZOOM, MAX_ZOOM + 1):
        x0, y1 = deg2tile(MIN_LAT, MIN_LON, z)
        x1, y0 = deg2tile(MAX_LAT, MAX_LON, z)
        for x in range(x0, x1 + 1):
            for xyz_y in range(y0, y1 + 1):
                url = (
                    tile_template.replace("{z}", str(z))
                    .replace("{x}", str(x))
                    .replace("{y}", str(xyz_y))
                )
                raw = fetch_bytes(url)
                blob = raw if raw[:2] == b"\x1f\x8b" else gzip.compress(raw)
                tms_y = (1 << z) - 1 - xyz_y
                cur.execute(
                    "INSERT INTO tiles (zoom_level, tile_column, tile_row, tile_data) VALUES (?, ?, ?, ?)",
                    (z, x, tms_y, blob),
                )
                tile_count += 1

    cur.execute(
        "CREATE UNIQUE INDEX tile_index ON tiles (zoom_level, tile_column, tile_row)"
    )
    conn.commit()
    conn.close()
    return tile_count


def main() -> None:
    root = Path(__file__).resolve().parent.parent
    out_dir = root / "mobile" / "android" / "app" / "src" / "main" / "assets" / "offline_map"
    sprites_dir = out_dir / "sprites"
    fonts_dir = out_dir / "fonts"
    sprites_dir.mkdir(parents=True, exist_ok=True)
    fonts_dir.mkdir(parents=True, exist_ok=True)

    style = json.loads(fetch_bytes(STYLE_URL).decode("utf-8"))
    tilejson = json.loads(fetch_bytes(PLANET_URL).decode("utf-8"))

    # 1. MBTiles
    mbtiles_path = out_dir / "lang_dai_hoc.mbtiles"
    tile_count = build_mbtiles(mbtiles_path, tilejson)

    # 2. Sprites
    for suffix in SPRITE_SUFFIXES:
        data = fetch_bytes(f"{SPRITE_BASE}{suffix}")
        (sprites_dir / f"ofm{suffix}").write_bytes(data)

    # 3. Fonts (ASCII + Latin Extended + Vietnamese + Punctuation)
    font_files = 0
    for stack in FONT_STACKS:
        stack_dir = fonts_dir / stack
        stack_dir.mkdir(parents=True, exist_ok=True)
        quoted = urllib.parse.quote(stack)
        for rng in GLYPH_RANGES:
            data = fetch_bytes(f"{FONT_BASE}/{quoted}/{rng}.pbf")
            (stack_dir / f"{rng}.pbf").write_bytes(data)
            font_files += 1

    # 4. Transform style JSON for 100% local offline paths
    sources = style.get("sources", {})
    sources.pop("ne2_shaded", None)
    sources["openmaptiles"] = {
        "type": "vector",
        "url": "mbtiles://__OFFLINE_DIR__/lang_dai_hoc.mbtiles",
    }
    style["sources"] = sources
    style["layers"] = [
        lyr for lyr in style.get("layers", []) if lyr.get("source") != "ne2_shaded"
    ]
    style["sprite"] = "file://__OFFLINE_DIR__/sprites/ofm"
    style["glyphs"] = "file://__OFFLINE_DIR__/fonts/{fontstack}/{range}.pbf"

    (out_dir / "style_template.json").write_text(
        json.dumps(style, ensure_ascii=False, separators=(",", ":")),
        encoding="utf-8",
    )
    (out_dir / "bundle_version.txt").write_text("v1\n", encoding="utf-8")

    total_bytes = sum(p.stat().st_size for p in out_dir.rglob("*") if p.is_file())
    print(
        f"Offline map bundle ready at {out_dir}:\n"
        f"  - lang_dai_hoc.mbtiles: {tile_count} tiles, {mbtiles_path.stat().st_size / 1024:.1f} KB\n"
        f"  - sprites: {len(SPRITE_SUFFIXES)} files\n"
        f"  - fonts: {font_files} glyph PBF files\n"
        f"  - TOTAL bundle size: {total_bytes / (1024 * 1024):.2f} MB ({total_bytes} bytes)"
    )


if __name__ == "__main__":
    main()
