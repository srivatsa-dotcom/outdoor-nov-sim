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
import urllib.parse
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
    from concurrent.futures import ThreadPoolExecutor
    img = Image.new(mode, (256 * len(xs), 256 * len(ys)))
    cells = [(i, j, x, y) for j, y in enumerate(ys) for i, x in enumerate(xs)]
    with ThreadPoolExecutor(8) as pool:  # street-level imagery is a few hundred tiles
        for (i, j, _, _), data in zip(cells, pool.map(lambda c: fetch(tmpl.format(z=z, x=c[2], y=c[3])), cells)):
            img.paste(Image.open(BytesIO(data)).convert(mode), (256 * i, 256 * j))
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


OVERPASS = "https://overpass-api.de/api/interpreter"
DEFAULT_BUILDING_H = 7.0  # shortcut: most OSM buildings here lack height tags; ~2 floors. Upgrade with a local building-height dataset.


OVERTURE_BUCKET = "overturemaps-us-west-2"


def overture_osm_like(lat, lon, half, log=print):
    """Buildings from Overture Maps (OpenStreetMap + Google Open Buildings + Microsoft), shaped like an
    Overpass answer so parse_buildings handles both. Reads only the parquet row groups that touch the square."""
    import pyarrow.compute as pc
    import pyarrow.dataset as ds
    import pyarrow.fs as pafs
    import xml.etree.ElementTree as ET
    with urllib.request.urlopen(f"https://{OVERTURE_BUCKET}.s3.amazonaws.com/?list-type=2&prefix=release/&delimiter=/", timeout=30) as r:
        root = ET.fromstring(r.read())
    rel = sorted(e.text for e in root.iter() if e.tag.endswith("Prefix") and e.text and e.text.count("/") == 2)[-1]
    (s, w), (n, e) = to_geo(lat, lon, -half, -half), to_geo(lat, lon, half, half)
    path = f"{DATA}/cache/overture-{hashlib.sha1(f'{rel}{s}{w}{n}{e}'.encode()).hexdigest()}.json"
    if os.path.exists(path):
        return json.load(open(path))
    log(f"Buildings: querying Overture Maps {rel.split('/')[1]} (about 30 s)")
    d = ds.dataset(f"{OVERTURE_BUCKET}/{rel}theme=buildings/type=building/", format="parquet",
                   filesystem=pafs.S3FileSystem(anonymous=True, region="us-west-2"))
    f = ((pc.field("bbox", "xmin") < e) & (pc.field("bbox", "xmax") > w) & (pc.field("bbox", "ymin") < n) & (pc.field("bbox", "ymax") > s))
    els = []
    for row in d.to_table(filter=f, columns=["geometry", "height", "num_floors"]).to_pylist():
        tags = {k: str(v) for k, v in (("height", row["height"]), ("building:levels", row["num_floors"])) if v}
        els += [{"geometry": [{"lat": y, "lon": x} for x, y in ring], "tags": tags} for ring in wkb_outer_rings(row["geometry"])]
    out = {"elements": els}
    json.dump(out, open(path, "w"))
    return out


def wkb_outer_rings(b):
    """Outer rings of a WKB Polygon or MultiPolygon, as lists of (lon, lat)."""
    import struct
    rings, pos = [], 0

    def u32(o, le):
        return struct.unpack_from("<I" if le else ">I", b, o)[0]

    def polygon(o):
        le = b[o] == 1
        nr, o = u32(o + 5, le), o + 9
        for k in range(nr):
            npt = u32(o, le)
            pts = struct.unpack_from(("<" if le else ">") + "d" * 2 * npt, b, o + 4)
            if k == 0:
                rings.append(list(zip(pts[0::2], pts[1::2])))
            o += 4 + 16 * npt
        return o
    le = b[0] == 1
    kind = u32(1, le) % 1000
    if kind == 3:
        polygon(pos)
    elif kind == 6:
        o = 9
        for _ in range(u32(5, le)):
            o = polygon(o)
    return rings


def fetch_buildings(lat, lon, half, log=print):
    """Building footprints in the square as ENU polygons with heights: Overture Maps, else OpenStreetMap."""
    os.makedirs(f"{DATA}/cache", exist_ok=True)
    try:
        return parse_buildings(overture_osm_like(lat, lon, half, log), lat, lon, half)
    except Exception as e:
        log(f"Overture Maps unavailable ({e}); using OpenStreetMap")
    (s, w), (n, e) = to_geo(lat, lon, -half, -half), to_geo(lat, lon, half, half)
    q = f'[out:json][timeout:90];way["building"]({s},{w},{n},{e});out geom;'
    data = urllib.parse.urlencode({"data": q}).encode()
    os.makedirs(f"{DATA}/cache", exist_ok=True)
    path = f"{DATA}/cache/osm-{hashlib.sha1(q.encode()).hexdigest()}"
    if os.path.exists(path):
        body = open(path, "rb").read()
    else:
        with urllib.request.urlopen(urllib.request.Request(OVERPASS, data=data, headers=HEADERS), timeout=120) as r:
            body = r.read()
        open(path, "wb").write(body)
    return parse_buildings(json.loads(body), lat, lon, half)


def parse_buildings(osm, lat, lon, half):
    out = []
    # shortcut: multipolygon relations (courtyard buildings) are skipped; add them if large complexes go missing.
    for el in osm.get("elements", []):
        pts = [to_enu(lat, lon, g["lat"], g["lon"]) for g in el.get("geometry", [])]
        if len(pts) > 1 and pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) < 3 or not all(abs(x) <= half and abs(y) <= half for x, y in pts):
            continue  # drop buildings cut by the square's edge
        if abs(poly_area(pts)) < 4:
            continue
        t = el.get("tags", {})
        h = _num(t.get("height")) or (_num(t.get("building:levels")) or 0) * 3.2 or DEFAULT_BUILDING_H
        out.append({"pts": [[round(x, 2), round(y, 2)] for x, y in pts], "h": round(min(h, 300), 1)})
    return out[:3000]


def _num(v):
    try:
        return float(str(v).split()[0].replace("m", ""))
    except (TypeError, ValueError, IndexError):
        return None


def poly_area(pts):
    return sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1])) / 2


def inside(pt, pts):
    x, y = pt
    hit = False
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            hit = not hit
    return hit


def free_spot(buildings, clearance=2.0, limit=60):
    """Nearest point to the origin at least `clearance` m from every building (spiral search)."""
    def ok(p):
        for b in buildings:
            if inside(p, b["pts"]) or any(math.dist(p, q) < clearance for q in b["pts"]):
                return False
            # also keep clear of the middle of long walls
            for (x1, y1), (x2, y2) in zip(b["pts"], b["pts"][1:] + b["pts"][:1]):
                dx, dy = x2 - x1, y2 - y1
                L = dx * dx + dy * dy or 1
                t = max(0, min(1, ((p[0] - x1) * dx + (p[1] - y1) * dy) / L))
                if math.dist(p, (x1 + t * dx, y1 + t * dy)) < clearance:
                    return False
        return True
    buildings = [b for b in buildings if any(math.hypot(x, y) < limit + 50 for x, y in b["pts"])]
    for r in range(0, limit):
        for k in range(max(1, int(2 * math.pi * r / 1.0))):
            a = 2 * math.pi * k / max(1, int(2 * math.pi * r / 1.0))
            p = (r * math.cos(a), r * math.sin(a))
            if ok(p):
                return p
    return (0.0, 0.0)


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
    tex_px = 4096  # ~0.12 m/px on a 500 m field, so roads and street markings stay sharp
    tex_note = "none"
    if imagery in IMAGERY:
        try:
            zi = zoom_for(lat, size / tex_px, 19)
            while True:
                ixs, iys = tile_range(lat, lon, half, zi)
                if len(ixs) * len(iys) <= 400 or zi <= 10:  # zoom 19 (~0.3 m/px) up to about a 1 km field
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

    buildings = []
    try:
        buildings = fetch_buildings(lat, lon, half, log)
        log(f"Buildings: {len(buildings)}")
    except Exception as e:  # buildings are optional; bare terrain still works
        log(f"Buildings unavailable ({e}); terrain only")
    json.dump(buildings, open(f"{out}/buildings.json", "w"))

    c = res // 2
    meta = {"id": wid, "lat": lat, "lon": lon, "size": size, "res": res, "min_elev": lo, "max_elev": hi,
            "range": rng, "center_h": float(h[c, c] - lo), "imagery": tex_note, "buildings": len(buildings)}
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


def buildings_sdf(meta):
    d = f"{DATA}/worlds/{meta['id']}"
    if not os.path.exists(f"{d}/buildings.json"):
        return ""
    heights = np.fromfile(f"{d}/heights.bin", "<f4")
    parts = []
    for i, b in enumerate(json.load(open(f"{d}/buildings.json"))):
        base = min(height_at(meta, heights, x, y) for x, y in b["pts"]) - 1.0  # sink 1 m so no gap on slopes
        pts = "".join(f"<point>{x} {y}</point>" for x, y in b["pts"])
        geom = f"<polyline>{pts}<height>{b['h'] + 1.0}</height></polyline>"
        parts.append(f'<collision name="b{i}"><pose>0 0 {base:.2f} 0 0 0</pose><geometry>{geom}</geometry></collision>'
                     f'<visual name="b{i}"><pose>0 0 {base:.2f} 0 0 0</pose><geometry>{geom}</geometry>'
                     '<material><ambient>0.85 0.82 0.76 1</ambient><diffuse>0.85 0.82 0.76 1</diffuse></material></visual>')
    if not parts:
        return ""
    return f'<model name="buildings"><static>true</static><link name="link">{"".join(parts)}</link></model>'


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
  {buildings_sdf(meta)}
  {robot_sdf}
</world>
</sdf>
"""
