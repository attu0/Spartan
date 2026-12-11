#!/usr/bin/env python3
"""Pre-cache map tiles for offline field use under assets/tiles/{z}/{x}/{y}.png.

Example:
  python3 tools/cache_tiles.py --lat 17.0542 --lon 74.2638 --radius-m 400 --zooms 16,17,18 --layer osm
"""

import argparse
import math
import os
import time
import urllib.error
import urllib.request

TILE_URLS = {
    "osm": "https://tile.openstreetmap.org/{z}/{x}/{y}.png",
    "satellite": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
}


def deg2num(lat_deg, lon_deg, zoom):
    lat_rad = math.radians(lat_deg)
    n = 2.0 ** zoom
    xtile = int((lon_deg + 180.0) / 360.0 * n)
    ytile = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return xtile, ytile


def download_field_tiles(lat, lon, radius_m, zooms, layer, out_dir, delay_s):
    dlat = radius_m / 111320.0
    dlon = radius_m / (111320.0 * max(0.1, math.cos(math.radians(lat))))
    url_tpl = TILE_URLS[layer]

    total = 0
    downloaded = 0
    skipped = 0
    failed = 0

    for z in zooms:
        x0, y0 = deg2num(lat + dlat, lon - dlon, z)
        x1, y1 = deg2num(lat - dlat, lon + dlon, z)
        x_min, x_max = min(x0, x1), max(x0, x1)
        y_min, y_max = min(y0, y1), max(y0, y1)
        max_tile = (1 << z) - 1
        x_min = max(0, x_min)
        y_min = max(0, y_min)
        x_max = min(max_tile, x_max)
        y_max = min(max_tile, y_max)

        for x in range(x_min, x_max + 1):
            for y in range(y_min, y_max + 1):
                total += 1
                dst = os.path.join(out_dir, str(z), str(x), f"{y}.png")
                if os.path.isfile(dst) and os.path.getsize(dst) > 0:
                    skipped += 1
                    continue
                os.makedirs(os.path.dirname(dst), exist_ok=True)
                url = url_tpl.format(z=z, x=x, y=y)
                req = urllib.request.Request(
                    url,
                    headers={"User-Agent": "SpartanRoverTileCache/1.0 (+offline-field-prep)"},
                )
                try:
                    with urllib.request.urlopen(req, timeout=10) as resp:
                        data = resp.read()
                    with open(dst, "wb") as f:
                        f.write(data)
                    downloaded += 1
                except (urllib.error.URLError, OSError) as exc:
                    failed += 1
                    print(f"WARN: failed {url}: {exc}")
                if delay_s > 0:
                    time.sleep(delay_s)

    print(
        f"Tile cache complete: total={total}, downloaded={downloaded}, "
        f"skipped={skipped}, failed={failed} -> {out_dir}"
    )
    return 0 if failed == 0 else 1


def main():
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_out = os.path.join(repo_root, "assets", "tiles")

    p = argparse.ArgumentParser(description="Pre-cache map tiles into assets/tiles/{z}/{x}/{y}.png")
    p.add_argument("--lat", type=float, required=True, help="Center latitude (deg)")
    p.add_argument("--lon", type=float, required=True, help="Center longitude (deg)")
    p.add_argument("--radius-m", type=float, default=300.0, help="Square half-width around center in meters")
    p.add_argument("--zooms", default="16,17,18,19", help="Comma-separated zoom levels (default: 16,17,18,19)")
    p.add_argument("--layer", choices=sorted(TILE_URLS.keys()), default="osm", help="Tile source layer")
    p.add_argument("--out", default=default_out, help="Output directory (default: assets/tiles)")
    p.add_argument("--delay", type=float, default=0.05, help="Delay between requests in seconds")
    args = p.parse_args()

    zooms = [int(z.strip()) for z in args.zooms.split(",") if z.strip()]
    return download_field_tiles(args.lat, args.lon, args.radius_m, zooms, args.layer, args.out, args.delay)


if __name__ == "__main__":
    raise SystemExit(main())
