"""Fetch a high-resolution aerial mosaic for gazebo-rs from Esri World Imagery.

Site: 48 deg 33'22.1"N 123 deg 22'55.0"W (Saanich, Vancouver Island, BC).

Why Esri and not Sentinel-2 / OpenAerialMap:
  * Sentinel-2 cloudless is natively 10 m/px - no road detail is recoverable.
  * OpenAerialMap has no coverage within 20 km of this site (verified via the
    STAC search at api.imagery.hotosm.org on 2026-12-17).
  * Esri World Imagery serves 0.3-0.6 m/px aerial photography here, which is
    what the scene actually needs: visible roads, field edges, building pads.

LICENCE - READ BEFORE COMMITTING ANYTHING THIS SCRIPT PRODUCES
  Esri World Imagery is © Esri and its licensors, used under the Esri
  "who is using ArcGIS" attribution terms. It may be *used* but the imagery
  itself may NOT be redistributed as a dataset. Therefore:
    * `assets/terrain/terrain_albedo.png` (the generated mosaic) is
      gitignored and must never be committed.
    * `assets/_cache/` (raw tiles) is gitignored too.
    * This script + THIRD_PARTY_LICENSES.md + the README note are what ship,
      so anyone who clones the repo can reproduce the texture themselves.

Outputs (into assets/terrain/):
  terrain_albedo.png   RGB mosaic, OUT_PX x OUT_PX, covering PATCH_M metres
"""
import math
import urllib.request
from pathlib import Path

from PIL import Image

LAT = 48.55614
LON = -123.38194

PATCH_M = 3000.0     # metres covered by the texture (square, centred on site)
ZOOM = 18            # Esri zoom level; ~0.4 m/px at this latitude
OUT_PX = 2048        # texture resolution handed to the renderer
TILE_PX = 256

OUT = Path(__file__).resolve().parent.parent / "assets" / "terrain"
CACHE = Path(__file__).resolve().parent.parent / "assets" / "_cache" / "tiles"

TILE_URL = ("https://server.arcgisonline.com/ArcGIS/rest/services/"
            "World_Imagery/MapServer/tile/{z}/{y}/{x}")
UA = {"User-Agent": "gazebo-rs (imagery fetch)"}


def metres_per_pixel(zoom: int, lat: float) -> float:
    """Web Mercator ground resolution, corrected for latitude."""
    return 156543.03392 * math.cos(math.radians(lat)) / (2 ** zoom)


def lonlat_to_pixel(lon: float, lat: float, zoom: int) -> tuple[float, float]:
    """Project lon/lat to absolute tile-space pixels at the given zoom."""
    n = 2 ** zoom
    x = (lon + 180.0) / 360.0 * n * TILE_PX
    r = math.radians(lat)
    y = (1.0 - math.log(math.tan(r) + 1.0 / math.cos(r)) / math.pi) / 2.0 * n * TILE_PX
    return x, y


def fetch_tile(zoom: int, x: int, y: int) -> Image.Image:
    """Download one tile (cached on disk) and return it as RGB."""
    path = CACHE / f"esri_z{zoom}_{x}_{y}.png"
    if not path.exists():
        url = TILE_URL.format(z=zoom, y=y, x=x)
        req = urllib.request.Request(url, headers=UA)
        with urllib.request.urlopen(req, timeout=60) as r:
            path.write_bytes(r.read())
    return Image.open(path).convert("RGB")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    CACHE.mkdir(parents=True, exist_ok=True)

    mpp = metres_per_pixel(ZOOM, LAT)
    print(f"zoom {ZOOM}: {mpp:.3f} m/pixel")

    cx, cy = lonlat_to_pixel(LON, LAT, ZOOM)
    half = int((PATCH_M / 2) / mpp)
    size = half * 2
    print(f"source patch: {size}x{size} px covering {PATCH_M} m")

    x0, y0 = int(cx) - half, int(cy) - half
    mosaic = Image.new("RGB", (size, size))
    tx0, tx1 = x0 // TILE_PX, (x0 + size) // TILE_PX
    ty0, ty1 = y0 // TILE_PX, (y0 + size) // TILE_PX
    total = (tx1 - tx0 + 1) * (ty1 - ty0 + 1)
    done = 0
    for tx in range(tx0, tx1 + 1):
        for ty in range(ty0, ty1 + 1):
            mosaic.paste(fetch_tile(ZOOM, tx, ty), (tx * TILE_PX - x0, ty * TILE_PX - y0))
            done += 1
            if done % 25 == 0:
                print(f"  tiles {done}/{total}")
    print(f"fetched {done} tiles")

    # Downsample to the texture resolution the renderer will use.
    tex = mosaic.resize((OUT_PX, OUT_PX), Image.LANCZOS)
    out_path = OUT / "terrain_albedo.png"
    tex.save(out_path)
    print(f"wrote {out_path} {tex.size} "
          f"({out_path.stat().st_size // 1024} kB)")
    print("NOTE: this file is gitignored - Esri imagery is not redistributable.")


if __name__ == "__main__":
    main()