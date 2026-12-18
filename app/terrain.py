"""Builds a Gazebo heightmap world for a real place.

Elevation: AWS Terrain Tiles (Terrarium PNG, free, no key).
Imagery: Esri World Imagery tiles (set IMAGERY=none to skip; check Esri's terms for your use).
Local frame: ENU, x east / y north, origin at the pinned point. Heightmap row 0 is north.
"""
import hashlib
import json
import math
import os
import re
import urllib.request
from io import BytesIO

import numpy as np
from PIL import Image

DATA = os.environ.get("DATA", "/data")
M_PER_DEG = 111320.0
DEM_URL = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium/{z}/{x}/{y}.png"
IMAGERY = {"esri": "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}"}
HEADERS = {"User-Agent": "field-nav-sim/0.1 (Gazebo world builder)"}


def to_enu(lat0, lon0, lat, lon):
    return (lon - lon0) * M_PER_DEG * math.cos(math.radians(lat0)), (lat - lat0) * M_PER_DEG


def to_geo(lat0, lon0, x, y):
    return lat0 + y / M_PER_DEG, lon0 + x / (M_PER_DEG * math.cos(math.radians(lat0)))


def tile_frac(lat, lon, z):
    n = 2 ** z
    return (lon + 180) / 360 * n, (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n


def fetch(url):
    os.makedirs(f"{DATA}/cache", exist_ok=True)
    path = f"{DATA}/cache/{hashlib.sha1(url.encode()).hexdigest()}"
    if os.path.exists(path):
        return open(path, "rb").read()
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=30) as r:
        body = r.read()
    open(path, "wb").write(body)
    return body


def mosaic(tmpl, z, xs, ys, mode):
    img = Image.new(mode, (256 * len(xs), 256 * len(ys)))
    for j, y in enumerate(ys):
        for i, x in enumerate(xs):
            img.paste(Image.open(BytesIO(fetch(tmpl.format(z=z, x=x, y=y)))).convert(mode), (256 * i, 256 * j))
    return img


def zoom_for(lat, m_per_px, zmax):
    return max(1, min(zmax, math.ceil(math.log2(156543.03 * math.cos(math.radians(lat)) / m_per_px))))


def tile_range(lat, lon, half, z):
    n, s = to_geo(lat, lon, 0, half)[0], to_geo(lat, lon, 0, -half)[0]
    w, e = to_geo(lat, lon, -half, 0)[1], to_geo(lat, lon, half, 0)[1]
    x0, y0 = tile_frac(n, w, z)
    x1, y1 = tile_frac(s, e, z)
    return range(int(x0), int(x1) + 1), range(int(y0), int(y1) + 1)


def bilinear(arr, px, py):
    px = np.clip(px, 0, arr.shape[1] - 1.001)
    py = np.clip(py, 0, arr.shape[0] - 1.001)
    x0, y0 = px.astype(int), py.astype(int)
    fx, fy = px - x0, py - y0
    a, b, c, d = arr[y0, x0], arr[y0, x0 + 1], arr[y0 + 1, x0], arr[y0 + 1, x0 + 1]
    return a * (1 - fx) * (1 - fy) + b * fx * (1 - fy) + c * (1 - fx) * fy + d * fx * fy


def world_id(lat, lon, size):
    return re.sub(r"[^0-9a-z_.-]", "", f"{lat:.5f}_{lon:.5f}_{int(size)}m".replace("-", "m"))


def build(lat, lon, size, imagery=None, log=print):
    if not (-85 <= lat <= 85 and -180 <= lon <= 180 and 50 <= size <= 3000):
        raise ValueError("lat must be within ±85, lon within ±180, size 50–3000 m")
    imagery = imagery or os.environ.get("IMAGERY", "esri")
    wid = world_id(lat, lon, size)
    out = f"{DATA}/worlds/{wid}"
    os.makedirs(out, exist_ok=True)
    res = 257 if size <= 600 else 513  # Gazebo heightmaps must be 2^n+1 square
    half = size / 2

    # elevation grid, row 0 = north edge, col 0 = west edge
    z = zoom_for(lat, size / (res - 1), 15)
    xs, ys = tile_range(lat, lon, half, z)
    log(f"Elevation: {len(xs)*len(ys)} tiles at zoom {z}")
    dem = np.asarray(mosaic(DEM_URL, z, xs, ys, "RGB"), dtype=np.float64)
    elev = dem[..., 0] * 256 + dem[..., 1] + dem[..., 2] / 256 - 32768
    t = np.linspace(-half, half, res)
    gx, gy = np.meshgrid(t, -t)  # gy runs north (+half) to south
    glat, glon = to_geo(lat, lon, gx, gy)
    fx, fy = tile_frac_np(glat, glon, z)
    h = bilinear(elev, (fx - xs.start) * 256, (fy - ys.start) * 256)
    lo, hi = float(h.min()), float(h.max())
    rng = max(hi - lo, 0.1)
    Image.fromarray(np.round((h - lo) / rng * 65535).astype(np.uint16)).save(f"{out}/heightmap.png")
    (h - lo).astype("<f4").tofile(f"{out}/heights.bin")
    Image.new("RGB", (64, 64), (128, 128, 255)).save(f"{out}/normal.png")

    # imagery texture covering the same square
    tex_px = 2048 if size > 600 else 1024
    tex_note = "none"
    if imagery in IMAGERY:
        try:
            zi = zoom_for(lat, size / tex_px, 19)
            while True:
                ixs, iys = tile_range(lat, lon, half, zi)
                if len(ixs) * len(iys) <= 100 or zi <= 10:
                    break
                zi -= 1
            log(f"Imagery: {len(ixs)*len(iys)} tiles at zoom {zi}")
            img = mosaic(IMAGERY[imagery], zi, ixs, iys, "RGB")
            (nx, ny), (sx, sy) = tile_frac(*to_geo(lat, lon, -half, half), zi), tile_frac(*to_geo(lat, lon, half, -half), zi)
            box = [(nx - ixs.start) * 256, (ny - iys.start) * 256, (sx - ixs.start) * 256, (sy - iys.start) * 256]
            img.crop([round(v) for v in box]).resize((tex_px, tex_px), Image.LANCZOS).save(f"{out}/texture.jpg", quality=88)
            tex_note = imagery
        except Exception as e:  # imagery is optional; terrain still works
            log(f"Imagery failed ({e}); using a plain grass texture")
    if tex_note == "none":
        Image.new("RGB", (64, 64), (86, 120, 70)).save(f"{out}/texture.jpg")

    c = res // 2
    meta = {"id": wid, "lat": lat, "lon": lon, "size": size, "res": res, "min_elev": lo, "max_elev": hi,
            "range": rng, "center_h": float(h[c, c] - lo), "imagery": tex_note}
    json.dump(meta, open(f"{out}/meta.json", "w"))
    log(f"World {wid}: {size} m square, elevation {lo:.1f}–{hi:.1f} m")
    return meta


def tile_frac_np(lat, lon, z):
    n = 2 ** z
    return (lon + 180) / 360 * n, (1 - np.arcsinh(np.tan(np.radians(lat))) / np.pi) / 2 * n


def height_at(meta, heights, x, y):
    """Terrain height (relative to min) at ENU x, y — same grid the world uses."""
    res, s = meta["res"], meta["size"]
    c = (x + s / 2) / s * (res - 1)
    r = (s / 2 - y) / s * (res - 1)
    return float(bilinear(heights.reshape(res, res), np.array([c]), np.array([r]))[0])


def world_sdf(meta, robot_sdf):
    d = f"{DATA}/worlds/{meta['id']}"
    s, rng = meta["size"], meta["range"]
    hm = f"<uri>{d}/heightmap.png</uri><size>{s} {s} {rng:.3f}</size><pos>0 0 0</pos>"
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
<world name="field">
  <physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
  <spherical_coordinates>
    <surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
    <latitude_deg>{meta['lat']}</latitude_deg><longitude_deg>{meta['lon']}</longitude_deg>
    <elevation>{meta['min_elev']:.2f}</elevation><heading_deg>0</heading_deg>
  </spherical_coordinates>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.8 0.85 0.78 1</background><sky></sky></scene>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 100 0 0 0</pose>
    <diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.2 -0.9</direction></light>
  <model name="terrain"><static>true</static><link name="link">
    <collision name="c"><geometry><heightmap>{hm}</heightmap></geometry></collision>
    <visual name="v"><geometry><heightmap><use_terrain_paging>false</use_terrain_paging>
      <texture><diffuse>{d}/texture.jpg</diffuse><normal>{d}/normal.png</normal><size>{s}</size></texture>{hm}</heightmap></geometry></visual>
  </link></model>
  {robot_sdf}
</world>
</sdf>
"""
