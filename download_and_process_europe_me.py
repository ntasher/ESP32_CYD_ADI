"""
download_and_process_europe_me.py
Downloads high-detail topographic basemap tiles (ESRI World Topo Map) covering
Europe & Middle East from the Netherlands to Jordan (Lat 29.0 - 54.0, Lon 3.0 - 39.5),
reprojects to an isotropic Equirectangular grid, and generates 180x180 JPEG tiles
fitting strictly within the available flash memory (with >20% reserve overhead).
"""

import os
import sys
import math
import time
import shutil
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from PIL import Image

Image.MAX_IMAGE_PIXELS = None

# --- CONFIGURATION ---
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CACHE_DIR = os.path.join(BASE_DIR, "map_source", "cache_z9_europe_me")
DATA_T_DIR = os.path.join(BASE_DIR, "data", "t")
BACKUP_DIR = os.path.join(BASE_DIR, "map_source", "sandiego_t_backup")

# Geographic Bounds
MAP_LAT_MAX = 54.000000
MAP_LAT_MIN = 29.000000
MAP_LON_MIN = 3.000000
MAP_LON_MAX = 39.500000

# ADI Target Grid Dimensions (Isotropic 1:1 square pixel aspect ratio)
MAP_PIXEL_W = 9720
MAP_PIXEL_H = 8856
TILE_COLS = 54
TILE_ROWS = 50
TILE_SIZE = 180

ZOOM = 9
JPEG_QUALITY = 45

# Flash Memory Budget Check
TOTAL_PARTITION_BYTES = 14942208 # 0xE40000 (~14.25 MB)
MAX_BUDGET_BYTES = int(TOTAL_PARTITION_BYTES * 0.80) # 11.40 MB (20% overhead)

def deg2num(lat_deg, lon_deg, zoom):
    lat_rad = math.radians(lat_deg)
    n = 2.0 ** zoom
    xtile = int((lon_deg + 180.0) / 360.0 * n)
    ytile = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return (xtile, ytile)

def num2deg(xtile, ytile, zoom):
    n = 2.0 ** zoom
    lon_deg = xtile / n * 360.0 - 180.0
    lat_rad = math.atan(math.sinh(math.pi * (1.0 - 2.0 * ytile / n)))
    lat_deg = math.degrees(lat_rad)
    return (lat_deg, lon_deg)

def latlon_to_mercator_px(lat_deg, lon_deg, zoom):
    n = 2.0 ** zoom
    gx = ((lon_deg + 180.0) / 360.0) * (n * 256.0)
    lat_rad = math.radians(lat_deg)
    gy = ((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0) * (n * 256.0)
    return (gx, gy)

def main():
    print("=" * 70)
    print("Europe & Middle East (Netherlands to Jordan) Map Processor for ESP32 ADI")
    print(f"Coverage: Lat [{MAP_LAT_MIN}..{MAP_LAT_MAX}], Lon [{MAP_LON_MIN}..{MAP_LON_MAX}]")
    print(f"Target Grid: {TILE_COLS} cols x {TILE_ROWS} rows ({TILE_COLS * TILE_ROWS} tiles)")
    print(f"Flash Budget (80% of 14.25MB): {MAX_BUDGET_BYTES / 1024 / 1024:.2f} MB")
    print("=" * 70)

    # 1. Backup existing data/t (San Diego) if not yet backed up
    if os.path.exists(DATA_T_DIR) and not os.path.exists(BACKUP_DIR):
        print(f"Backing up current map tiles to: {BACKUP_DIR} ...")
        shutil.copytree(DATA_T_DIR, BACKUP_DIR)
        print("Backup complete.\n")

    # 2. Determine Web Mercator Tiles at Zoom 9
    x_min, y_min = deg2num(MAP_LAT_MAX, MAP_LON_MIN, ZOOM) # NW: Lat 54, Lon 3.0 -> (260, 164)
    x_max, y_max = deg2num(MAP_LAT_MIN, MAP_LON_MAX, ZOOM) # SE: Lat 29, Lon 39.5 -> (312, 212)
    
    src_cols = x_max - x_min + 1
    src_rows = y_max - y_min + 1
    total_src_tiles = src_cols * src_rows

    print(f"Source Web Mercator Extent at Zoom {ZOOM}:")
    print(f"X: {x_min} .. {x_max} ({src_cols} cols)")
    print(f"Y: {y_min} .. {y_max} ({src_rows} rows)")
    print(f"Total tiles to download: {total_src_tiles}\n")

    os.makedirs(CACHE_DIR, exist_ok=True)
    headers = {"User-Agent": "Mozilla/5.0 (ESP32-ADI-Europe-MiddleEast/1.0)"}

    # 3. Parallel Download with retry
    tile_list = [(x, y) for x in range(x_min, x_max + 1) for y in range(y_min, y_max + 1)]
    
    def fetch_tile(xy):
        x, y = xy
        path = os.path.join(CACHE_DIR, f"{x}_{y}.jpg")
        if os.path.exists(path) and os.path.getsize(path) > 100:
            return True
        url = f"https://server.arcgisonline.com/ArcGIS/rest/services/World_Topo_Map/MapServer/tile/{ZOOM}/{y}/{x}.jpg"
        req = urllib.request.Request(url, headers=headers)
        for attempt in range(4):
            try:
                with urllib.request.urlopen(req, timeout=8) as resp:
                    data = resp.read()
                    with open(path, "wb") as f:
                        f.write(data)
                    return True
            except Exception:
                time.sleep(0.3 * (attempt + 1))
        return False

    print("Downloading Zoom 9 source tiles ...")
    t0 = time.time()
    with ThreadPoolExecutor(max_workers=24) as executor:
        results = list(executor.map(fetch_tile, tile_list))

    downloaded = sum(1 for r in results if r)
    print(f"Download completed: {downloaded}/{total_src_tiles} tiles in {time.time() - t0:.1f}s\n")

    # 4. Assemble into Stitched Master Image
    master_w = src_cols * 256
    master_h = src_rows * 256
    print(f"Assembling stitched image: {master_w} x {master_h} pixels (~{master_w*master_h*3/1024/1024:.1f} MB RAM)...")
    t_asm = time.time()
    master_img = Image.new("RGB", (master_w, master_h), (210, 230, 248))

    for x in range(x_min, x_max + 1):
        for y in range(y_min, y_max + 1):
            tile_path = os.path.join(CACHE_DIR, f"{x}_{y}.jpg")
            if os.path.exists(tile_path) and os.path.getsize(tile_path) > 100:
                try:
                    tile_im = Image.open(tile_path)
                    px = (x - x_min) * 256
                    py = (y - y_min) * 256
                    master_img.paste(tile_im, (px, py))
                except Exception as e:
                    pass

    print(f"Stitched master image assembled in {time.time() - t_asm:.1f}s\n")

    # 5. Clean & Recreate data/t
    if os.path.exists(DATA_T_DIR):
        shutil.rmtree(DATA_T_DIR)
    os.makedirs(DATA_T_DIR, exist_ok=True)

    # 6. Reproject and Generate Equirectangular Tiles
    print(f"Reprojecting and generating {TILE_COLS} cols x {TILE_ROWS} rows = {TILE_COLS * TILE_ROWS} tiles...")
    t_gen = time.time()
    total_bytes = 0
    saved_tiles = 0

    origin_gx = x_min * 256.0
    origin_gy = y_min * 256.0

    for col in range(TILE_COLS):
        col_dir = os.path.join(DATA_T_DIR, str(col))
        os.makedirs(col_dir, exist_ok=True)

        for row in range(TILE_ROWS):
            # Compute corners of this tile in Equirectangular coordinates: (NW, SW, SE, NE)
            quad = []
            for px_off, py_off in [(0, 0), (0, TILE_SIZE), (TILE_SIZE, TILE_SIZE), (TILE_SIZE, 0)]:
                tx = col * TILE_SIZE + px_off
                ty = row * TILE_SIZE + py_off

                # Equirectangular linear coordinates
                lon = MAP_LON_MIN + (tx / MAP_PIXEL_W) * (MAP_LON_MAX - MAP_LON_MIN)
                lat = MAP_LAT_MAX - (ty / MAP_PIXEL_H) * (MAP_LAT_MAX - MAP_LAT_MIN)

                # Convert to Web Mercator global pixel
                gx, gy = latlon_to_mercator_px(lat, lon, ZOOM)
                sx = gx - origin_gx
                sy = gy - origin_gy

                # Clamp to master image bounds
                sx = max(0.0, min(float(master_w - 1), sx))
                sy = max(0.0, min(float(master_h - 1), sy))
                quad.extend([sx, sy])

            # Quad transform from master image directly into 180x180 tile
            tile = master_img.transform((TILE_SIZE, TILE_SIZE), Image.QUAD, quad, resample=Image.BILINEAR)

            out_path = os.path.join(col_dir, f"{row}.jpg")
            tile.save(out_path, format="JPEG", quality=JPEG_QUALITY, optimize=True)

            f_sz = os.path.getsize(out_path)
            total_bytes += f_sz
            saved_tiles += 1

        if (col + 1) % 10 == 0 or col == TILE_COLS - 1:
            print(f"Col {col + 1:2d}/{TILE_COLS} | Saved: {saved_tiles:4d} tiles | "
                  f"Size: {total_bytes / 1024 / 1024:.2f} MB | Elapsed: {time.time() - t_gen:.1f}s")

    t_total = time.time() - t0
    free_margin = (TOTAL_PARTITION_BYTES - total_bytes) / TOTAL_PARTITION_BYTES * 100.0

    print("\n" + "=" * 70)
    print("Tile Generation Finished!")
    print(f"Total tiles generated: {saved_tiles}")
    print(f"Total dataset size: {total_bytes / 1024 / 1024:.2f} MB ({total_bytes} bytes)")
    print(f"Average tile size: {total_bytes / saved_tiles:.0f} bytes")
    print(f"Partition usage: {total_bytes / TOTAL_PARTITION_BYTES * 100:.1f}%")
    print(f"Remaining Flash Overhead Margin: {free_margin:.1f}% (Required: >= 20.0%)")
    print(f"Total execution time: {t_total:.1f}s")
    print("=" * 70)

    if total_bytes > MAX_BUDGET_BYTES:
        print("WARNING: Dataset exceeds 80% partition budget!")
    else:
        print("SUCCESS: Dataset fits strictly within partition with >20% overhead margin!")

if __name__ == "__main__":
    main()
