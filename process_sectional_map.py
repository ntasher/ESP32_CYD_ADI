"""
process_sectional_map.py
Processes the FAA Los Angeles Sectional Chart (Los Angeles SEC.tif)
into 180x180 JPEG tiles for the ESP32-S3 ADI / Moving Map display,
covering exclusively the region within a 200KM radius of San Diego.
"""

import os
import sys
import math
import time
import shutil
from PIL import Image
import pyproj

Image.MAX_IMAGE_PIXELS = None

# --- CONFIGURATION ---
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(BASE_DIR, "map_source", "LA sectional")
TIFF_PATH = os.path.join(MAP_DIR, "Los Angeles SEC.tif")
DATA_T_DIR = os.path.join(BASE_DIR, "data", "t")
BACKUP_DIR = os.path.join(BASE_DIR, "map_source", "israel_t_backup")

# San Diego Reference Center (KSAN Airport)
SD_LAT = 32.733600
SD_LON = -117.189700
RADIUS_KM = 200.0

# Geographic Bounds
MAP_LAT_MAX = 34.550000
MAP_LAT_MIN = 32.000000
MAP_LON_MIN = -119.350000
MAP_LON_MAX = -115.029803

MAP_PIXEL_W = 9507
MAP_PIXEL_H = 6680
TILE_COLS = 53
TILE_ROWS = 38
TILE_SIZE = 180

JPEG_QUALITY = 45

# Great-circle distance in km
def haversine_km(lat1, lon1, lat2, lon2):
    R = 6371.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    return 2.0 * R * math.asin(math.sqrt(a))

def main():
    print("=" * 60)
    print("San Diego 200KM Sectional Map Processor for ESP32 ADI")
    print("=" * 60)

    if not os.path.exists(TIFF_PATH):
        print(f"ERROR: Source GeoTIFF not found at: {TIFF_PATH}")
        sys.exit(1)

    # 1. Backup existing data/t if needed
    if os.path.exists(DATA_T_DIR) and not os.path.exists(BACKUP_DIR):
        print(f"Backing up existing map tiles to: {BACKUP_DIR} ...")
        shutil.copytree(DATA_T_DIR, BACKUP_DIR)
        print("Backup complete.")

    # 2. Setup Projections
    p_geo = pyproj.Proj("epsg:4326")
    p_lcc = pyproj.Proj(
        "+proj=lcc +lat_1=38.66666666666666 +lat_2=33.33333333333334 "
        "+lat_0=34.16666666666666 +lon_0=-118.4666666666667 +x_0=0 +y_0=0 "
        "+ellps=GRS80 +datum=NAD83 +units=m +no_defs"
    )
    to_lcc = pyproj.Transformer.from_proj(p_geo, p_lcc, always_xy=True)

    # World file parameters (from Los Angeles SEC.tfw)
    dx = 42.3350312379
    dy = -42.3359715248
    x0 = -350999.2901801879
    y0 = 277717.8196927544

    # 3. Load Source Image ROI
    t_start = time.time()
    print("Opening Los Angeles SEC.tif ...")
    src_img = Image.open(TIFF_PATH)
    src_w, src_h = src_img.size
    print(f"Source size: {src_w} x {src_h} ({src_img.mode})")

    # ROI covering the required region
    crop_box = (6200, 5300, 16100, 12349)
    print(f"Loading Region of Interest {crop_box} into RAM ...")
    roi = src_img.crop(crop_box)
    roi.load()
    rx0, ry0 = crop_box[0], crop_box[1]
    print(f"ROI loaded: {roi.size} in {time.time() - t_start:.2f}s")

    # 4. Clean & recreate data/t
    if os.path.exists(DATA_T_DIR):
        shutil.rmtree(DATA_T_DIR)
    os.makedirs(DATA_T_DIR, exist_ok=True)

    # Half diagonal of a tile in km for intersection testing
    tile_diag_km = (TILE_SIZE * 0.042335 * math.sqrt(2)) / 2.0

    print(f"\nProcessing tile grid: {TILE_COLS} columns x {TILE_ROWS} rows...")
    print(f"Filtering tiles to 200KM radius around San Diego ({SD_LAT}, {SD_LON}) ...\n")

    saved_tiles = 0
    skipped_tiles = 0
    total_bytes = 0

    t_tile_start = time.time()

    for col in range(TILE_COLS):
        col_dir = os.path.join(DATA_T_DIR, str(col))
        col_dir_created = False

        for row in range(TILE_ROWS):
            # Tile center coordinates
            px_c = (col + 0.5) * TILE_SIZE
            py_c = (row + 0.5) * TILE_SIZE
            c_lon = MAP_LON_MIN + (px_c / MAP_PIXEL_W) * (MAP_LON_MAX - MAP_LON_MIN)
            c_lat = MAP_LAT_MAX - (py_c / MAP_PIXEL_H) * (MAP_LAT_MAX - MAP_LAT_MIN)

            # Distance to San Diego
            dist_km = haversine_km(SD_LAT, SD_LON, c_lat, c_lon)

            # Check if tile intersects 200KM radius
            if dist_km > (RADIUS_KM + tile_diag_km):
                skipped_tiles += 1
                continue

            # Compute source quad for this tile: (NW, SW, SE, NE)
            quad = []
            for px_off, py_off in [(0, 0), (0, TILE_SIZE), (TILE_SIZE, TILE_SIZE), (TILE_SIZE, 0)]:
                px = col * TILE_SIZE + px_off
                py = row * TILE_SIZE + py_off
                lon = MAP_LON_MIN + (px / MAP_PIXEL_W) * (MAP_LON_MAX - MAP_LON_MIN)
                lat = MAP_LAT_MAX - (py / MAP_PIXEL_H) * (MAP_LAT_MAX - MAP_LAT_MIN)

                lx, ly = to_lcc.transform(lon, lat)
                sx = (lx - x0) / dx - rx0
                sy = (ly - y0) / dy - ry0

                # Clamp within ROI
                sx = max(0.0, min(float(roi.size[0] - 1), sx))
                sy = max(0.0, min(float(roi.size[1] - 1), sy))
                quad.extend([sx, sy])

            # Quad transform and convert to RGB
            tile_p = roi.transform((TILE_SIZE, TILE_SIZE), Image.QUAD, quad, resample=Image.NEAREST)
            tile_rgb = tile_p.convert("RGB")

            if not col_dir_created:
                os.makedirs(col_dir, exist_ok=True)
                col_dir_created = True

            out_path = os.path.join(col_dir, f"{row}.jpg")
            tile_rgb.save(out_path, format="JPEG", quality=JPEG_QUALITY, optimize=True)

            f_sz = os.path.getsize(out_path)
            total_bytes += f_sz
            saved_tiles += 1

        if (col + 1) % 10 == 0 or col == TILE_COLS - 1:
            elapsed = time.time() - t_tile_start
            print(f"Col {col + 1}/{TILE_COLS} | Saved: {saved_tiles} tiles | "
                  f"Skipped: {skipped_tiles} | Size: {total_bytes / 1024 / 1024:.2f} MB | "
                  f"Elapsed: {elapsed:.1f}s")

    t_total = time.time() - t_start
    print("\n" + "=" * 60)
    print("Tile Generation Finished!")
    print(f"Total tiles generated: {saved_tiles}")
    print(f"Total tiles skipped (outside 200KM): {skipped_tiles}")
    print(f"Total dataset size: {total_bytes / 1024 / 1024:.2f} MB ({total_bytes} bytes)")
    print(f"Average tile size: {total_bytes / saved_tiles:.0f} bytes")
    print(f"Total execution time: {t_total:.2f}s")
    print("=" * 60)

if __name__ == "__main__":
    main()
