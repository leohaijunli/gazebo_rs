"""Fetch a tight 3 km patch of DEM + Sentinel-2 imagery for gazebo-rs.

Same site as the flight-sim assets (48 deg 33'22.1"N 123 deg 22'55.0"W,
Saanich, Vancouver Island) but a much smaller footprint so the satellite
texture has far more screen-space detail:

  patch  3 km x 3 km
  DEM    Copernicus GLO-30, native 10 m/px  -> 300x300 (16-bit PNG)
  albedo Sentinel-2 cloudless, native 10 m/px -> 300x300, upsampled to 2048x2048

The Sentinel-2 quarterly mosaic is natively 10 m/px, so 2048x2048 from a 3 km
patch means each source pixel covers ~6.8 output pixels. Upsampling does not
invent detail, but it lets the renderer sample the texture with mipmaps and
bilinear filtering instead of aliasing a 300 px image across the screen.

Licences (both openly redistributable, recorded in THIRD_PARTY_LICENSES.md):
  * Copernicus GLO-30 DEM           - ESA/Copernicus open data
  * Sentinel-2 Quarterly Cloudless  - CC-BY-4.0 (ESA Copernicus Sentinel data)
"""
import json
import urllib.request
from pathlib import Path

import numpy as np
import rasterio
from rasterio.windows import Window
from PIL import Image, ImageFilter

LAT = 48.55614
LON = -123.38194

TILE_M = 10.0            # native pixel size of the Sentinel-2 mosaic
PATCH_M = 3000.0         # 3 km footprint
PATCH_PX = int(PATCH_M / TILE_M)   # 300 output pixels for both maps
OUT_PX = 2048            # upsampled albedo texture size

# The GLO-30 DEM tile is a 1x1 degree GeoTIFF in EPSG:4326 (3600x3600 px,
# ~30 m/px), while the Sentinel-2 mosaic is UTM 10N at 10 m/px. Each source is
# window-read in its own coordinate system, then resampled to PATCH_PX.
DEM_TILE_PX = 3600       # 1 degree / 3600 px
DEM_M_PER_PX = 30.0
DEM_PATCH_PX = int(PATCH_M / DEM_M_PER_PX)   # ~100 px at native DEM resolution
OUT = Path(r"C:\Users\leeli\Downloads\gazebo-rs\assets\terrain")
TMP = Path(r"C:\Users\leeli\Downloads\gazebo-rs\assets\_cache")

DEM_URL = (
    "https://copernicus-dem-30m.s3.amazonaws.com/"
    "Copernicus_DSM_COG_10_N48_00_W124_00_DEM/"
    "Copernicus_DSM_COG_10_N48_00_W124_00_DEM.tif"
)
S2_BASE = "https://data.source.coop/tge-labs/sentinel-2-quarterly-cloudless-mosaics"
S2_TILE = "10UDU_0_0"
S2_YEAR, S2_QN = "2024", "Q2"

UA = {"User-Agent": "gazebo-rs (terrain fetch)"}


def fetch(url: str, timeout: int = 1800) -> bytes:
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.read()


def cached(name: str, url: str) -> Path:
    TMP.mkdir(parents=True, exist_ok=True)
    p = TMP / name
    if not p.exists():
        print(f"downloading {name} ...")
        p.write_bytes(fetch(url))
    print(f"  {name}: {p.stat().st_size // 1_000_000} MB")
    return p


def read_window_utm(path: Path, band: int, half: int) -> np.ndarray:
    """Window-read a PATCH_PX x PATCH_PX UTM block centred on the site."""
    easting = 471816.58
    northing = 5378186.3
    with rasterio.open(path) as ds:
        t = ds.transform
        px = (easting - t.c) / t.a
        py = (t.f - northing) / (-t.e)
        win = Window(int(px) - half, int(py) - half, PATCH_PX, PATCH_PX)
        arr = ds.read(band, window=win).astype(np.float32)
    arr[~np.isfinite(arr)] = 0.0
    return arr


def read_window_geo(path: Path, band: int) -> np.ndarray:
    """Window-read the DEM patch in geographic (EPSG:4326) coordinates."""
    with rasterio.open(path) as ds:
        px, py = ~ds.transform * (LON, LAT)
        half = DEM_PATCH_PX // 2
        win = Window(int(px) - half, int(py) - half, DEM_PATCH_PX, DEM_PATCH_PX)
        arr = ds.read(band, window=win).astype(np.float32)
    arr[~np.isfinite(arr)] = 0.0
    return arr


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    half = PATCH_PX // 2

    # --- 1. DEM heightmap -------------------------------------------------
    # Native DEM is ~30 m/px, so the 3 km patch is only ~100 px. Resample up to
    # PATCH_PX with a mild smoothing pass so the heightfield has no staircase
    # artefacts once the renderer interpolates it.
    dem = read_window_geo(cached("dem_tile.tif", DEM_URL), 1)
    dem[dem < -1000] = 0.0
    dem = np.clip(dem, 0.0, 900.0)
    print(f"DEM native patch: {dem.shape} min {dem.min():.1f} max {dem.max():.1f} mean {dem.mean():.1f}")

    dem_img = Image.fromarray(dem, mode="F").resize((PATCH_PX, PATCH_PX), Image.BILINEAR)
    dem = np.asarray(dem_img, dtype=np.float32)
    # Mild 3x3 box blur (numpy, since Pillow cannot filter 32-bit float images).
    pad = np.pad(dem, 1, mode="edge")
    dem = (pad[0:-2, 0:-2] + pad[0:-2, 1:-1] + pad[0:-2, 2:]
           + pad[1:-1, 0:-2] + pad[1:-1, 1:-1] + pad[1:-1, 2:]
           + pad[2:, 0:-2] + pad[2:, 1:-1] + pad[2:, 2:]) / 9.0
    dmin, dmax = float(dem.min()), float(dem.max())
    print(f"DEM resampled: {dem.shape} min {dmin:.1f} max {dmax:.1f} mean {dem.mean():.1f}")

    # Store elevation directly: 16-bit PNG where value/65535*1000 m - 500 m,
    # i.e. a linear map covering -500..+500 m MSL with ~1.5 cm precision.
    norm = np.clip((dem + 500.0) / 1000.0, 0.0, 1.0)
    Image.fromarray((norm * 65535).astype(np.uint16)).save(OUT / "terrain_height.png")
    print("terrain_height.png", PATCH_PX, "px")

    # --- 2. Satellite albedo ----------------------------------------------
    # Each band ships as its own single-band COG, so always read band 1.
    stack = []
    for band in (4, 3, 2):  # R, G, B
        name = f"{S2_TILE}_B{band:02d}.tif"
        arr = read_window_utm(cached(name, f"{S2_BASE}/{S2_YEAR}/{S2_QN}/{S2_TILE}/B{band:02d}.tif"), 1, half)
        arr[arr < -1000] = 0.0
        stack.append(arr)
        print(f"  B{band:02d} {arr.shape} max {arr.max():.1f}")

    rgb = np.stack(stack, axis=-1)  # already R,G,B order
    for c in range(3):
        ch = rgb[..., c]
        valid = ch[ch > 0]
        if valid.size == 0:
            continue
        lo, hi = np.percentile(valid, [1.0, 99.0])
        rgb[..., c] = np.clip((ch - lo) / max(hi - lo, 1e-6), 0.0, 1.0)
    rgb = rgb ** 0.85
    mean = rgb.mean(axis=-1, keepdims=True)
    rgb = np.clip(mean + (rgb - mean) * 1.18, 0.0, 1.0)

    img = Image.fromarray((rgb * 255).astype(np.uint8))
    # Lanczos upsample, then a light unsharp to recover perceived edge crispness
    # lost when stretching 300 px across 2048 px.
    img = img.resize((OUT_PX, OUT_PX), Image.LANCZOS)
    img = img.filter(ImageFilter.UnsharpMask(radius=2, percent=90, threshold=2))
    img.save(OUT / "terrain_albedo.png")
    print("terrain_albedo.png", img.size)

    # --- 3. Metadata -------------------------------------------------------
    meta = {
        "site": {"lat_deg": LAT, "lon_deg": LON},
        "patch_m": PATCH_M,
        "native_px_m": TILE_M,
        "height_px": PATCH_PX,
        "height_encoding": "uint16 linear: metres = value/65535*1000 - 500",
        "height_range_m": [dmin, dmax],
        "albedo_px": [OUT_PX, OUT_PX],
        "albedo_source_px": PATCH_PX,
        "albedo_upsampled": True,
        "pad_radius_m": 60.0,
        "pad_height_m": float(np.median(dem[half - 8:half + 8, half - 8:half + 8])),
        "imagery": {
            "name": "Sentinel-2 Quarterly Cloudless Mosaics (ESA Copernicus)",
            "tile": S2_TILE,
            "quarter": f"{S2_YEAR} {S2_QN}",
            "licence": "CC-BY-4.0 (ESA Copernicus Sentinel data)",
        },
        "elevation": {
            "name": "Copernicus GLO-30 DEM",
            "licence": "ESA/Copernicus open data",
        },
    }
    (OUT / "terrain_meta.json").write_text(json.dumps(meta, indent=2))
    print("terrain_meta.json written; pad height", round(meta["pad_height_m"], 1), "m")


if __name__ == "__main__":
    main()