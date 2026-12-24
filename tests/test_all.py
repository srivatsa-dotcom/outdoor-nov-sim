"""Tests for everything that runs without Gazebo: python3 -m unittest discover tests"""
import io, json, math, os, sys, tempfile, threading, unittest, urllib.request, zipfile
import xml.etree.ElementTree as ET
from types import SimpleNamespace
import numpy as np
from PIL import Image

TMP = tempfile.mkdtemp()
os.environ["DATA"] = TMP
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import models, robots, sim, terrain  # noqa: E402
from navigator import Controller, robot_transform  # noqa: E402


def fake_world(wid="test_world", size=200, res=257):
    d = f"{TMP}/worlds/{wid}"
    os.makedirs(d, exist_ok=True)
    t = np.linspace(0, 1, res)
    h = (np.add.outer(t, t) * 5).astype("<f4")  # gentle slope
    h.tofile(f"{d}/heights.bin")
    meta = {"id": wid, "lat": 46.8, "lon": -71.2, "size": size, "res": res, "min_elev": 20.0,
            "max_elev": 30.0, "range": 10.0, "center_h": float(h[res // 2, res // 2]), "imagery": "none"}
    json.dump(meta, open(f"{d}/meta.json", "w"))
    return meta


def make_zip(files):
    b = io.BytesIO()
    with zipfile.ZipFile(b, "w") as z:
        for n, c in files.items():
            z.writestr(n, c)
    p = tempfile.mktemp(suffix=".zip")
    open(p, "wb").write(b.getvalue())
    return p


class Worlds(unittest.TestCase):
    def test_every_builtin_makes_valid_world_xml(self):
        meta = fake_world()
        for key in models.BUILTIN:
            snippet, joints, topic = models.robot_xml(key, 0, 0, 3.0)
            root = ET.fromstring(terrain.world_sdf(meta, snippet).split("?>", 1)[1])
            w = root.find("world")
            self.assertEqual(w.get("name"), "field")
            self.assertIsNotNone(w.find("spherical_coordinates"))
            if key != "drone":
                m = w.find("model[@name='robot']")
                self.assertIsNotNone(m.find("plugin[@name='gz::sim::systems::DiffDrive']"), key)
                links = {l.get("name") for l in m.findall("link")}
                for j in m.findall("joint"):
                    self.assertIn(j.find("parent").text, links, key)
                    self.assertIn(j.find("child").text, links, key)
                ctrl = {p.find("joint_name").text for p in m.findall("plugin[@name='gz::sim::systems::JointPositionController']")}
                self.assertEqual(ctrl, set(joints), key)
        self.assertEqual(models.robot_xml("humanoid", 0, 0, 0)[1], ["l_shoulder", "r_shoulder", "l_hip", "l_knee", "r_hip", "r_knee"])

    def test_height_lookup_matches_grid(self):
        meta = fake_world()
        h = np.fromfile(f"{TMP}/worlds/test_world/heights.bin", "<f4")
        self.assertAlmostEqual(terrain.height_at(meta, h, 0, 0), meta["center_h"], places=3)
        self.assertAlmostEqual(terrain.height_at(meta, h, -100, 100), 0.0, places=3)  # NW corner = row 0, col 0

    def test_geo_roundtrip(self):
        x, y = terrain.to_enu(46.8, -71.2, *terrain.to_geo(46.8, -71.2, 123.0, -45.0))
        self.assertAlmostEqual(x, 123.0, places=6)
        self.assertAlmostEqual(y, -45.0, places=6)


class Buildings(unittest.TestCase):
    def test_osm_parse_world_and_spawn(self):
        meta = fake_world("bworld")
        sq = lambda cx, cy, r: [{"lat": la, "lon": lo} for la, lo in (terrain.to_geo(46.8, -71.2, cx + dx, cy + dy) for dx, dy in [(-r, -r), (r, -r), (r, r), (-r, r), (-r, -r)])]
        osm = {"elements": [{"geometry": sq(0, 0, 5), "tags": {"building:levels": "3"}},     # the pinned house
                            {"geometry": sq(30, 0, 4), "tags": {"height": "12 m"}},
                            {"geometry": sq(0, 99, 5), "tags": {}},                         # cut by the edge: dropped
                            {"geometry": sq(-30, 0, 4), "tags": {}}]}
        b = terrain.parse_buildings(osm, 46.8, -71.2, 100)
        self.assertEqual([x["h"] for x in b], [9.6, 12.0, terrain.DEFAULT_BUILDING_H])
        self.assertTrue(terrain.inside((0, 0), b[0]["pts"]))
        x, y = terrain.free_spot(b)
        self.assertFalse(any(terrain.inside((x, y), q["pts"]) for q in b))
        self.assertGreaterEqual(math.hypot(x, y), 7 - 0.01)  # outside the 10 m house plus 2 m clearance
        json.dump(b, open(f"{TMP}/worlds/bworld/buildings.json", "w"))
        w = ET.fromstring(terrain.world_sdf(meta, "").split("?>", 1)[1]).find("world")
        self.assertEqual(len(w.findall("model[@name='buildings']/link/collision/geometry/polyline")), 3)
        snippet = sim.prepare("bworld", "skid4")
        pose = ET.parse(f"{sim.RUN}/world.sdf").getroot().find("world/model[@name='robot']/pose").text.split()
        self.assertEqual((round(float(pose[0]), 2), round(float(pose[1]), 2)), (round(x, 2), round(y, 2)))


    def test_wkb_rings(self):
        import struct
        def poly(rings):  # little-endian WKB polygon
            out = struct.pack("<BII", 1, 3, len(rings))
            for r in rings:
                out += struct.pack("<I", len(r)) + b"".join(struct.pack("<dd", *p) for p in r)
            return out
        outer, hole = [(0, 0), (1, 0), (1, 1), (0, 0)], [(.2, .2), (.3, .2), (.3, .3), (.2, .2)]
        self.assertEqual(terrain.wkb_outer_rings(poly([outer, hole])), [outer])
        multi = struct.pack("<BII", 1, 6, 2) + poly([outer, hole]) + poly([hole])
        self.assertEqual(terrain.wkb_outer_rings(multi), [outer, hole])


    def test_road_surfaces(self):
        meta = fake_world("rworld")
        d = f"{TMP}/worlds/rworld"
        photo = Image.new("RGB", (200, 200), (60, 60, 62))          # dark asphalt everywhere...
        photo.paste((190, 188, 182), (0, 0, 200, 100))               # ...light grey cement in the north half
        photo.save(f"{d}/texture.jpg")
        geo = lambda pts: [list(reversed(terrain.to_geo(46.8, -71.2, x, y))) for x, y in pts]
        roads = [{"pts": geo([(-60, 50), (60, 50)]), "cls": "residential", "surface": ""},
                 {"pts": geo([(-60, -50), (60, -50)]), "cls": "residential", "surface": ""},
                 {"pts": geo([(0, -80), (0, -20)]), "cls": "track", "surface": ""},
                 {"pts": geo([(-200, 0), (-150, 0)]), "cls": "residential", "surface": ""}]  # outside: dropped
        kept = terrain.build_roads(meta, roads, d, log=lambda m: None)
        self.assertEqual([r["mat"] for r in kept], ["concrete", "asphalt", "dirt"])
        obj = open(f"{d}/roads.obj").read()
        self.assertEqual(obj.count("\nf "), 2 * sum(len(r["pts"]) - 1 for r in kept))
        self.assertTrue(all(os.path.exists(f"{d}/{m}.png") for m in ("concrete", "asphalt", "dirt")))
        self.assertIn("roads.obj", terrain.world_sdf(meta, ""))


class Robots(unittest.TestCase):
    def test_install_sdf_with_manifest(self):
        r = robots.install(make_zip({"rover/model.sdf": "<sdf version='1.9'><model name='x'/></sdf>",
                                     "rover/robot.yaml": "name: Field rover\ntype: wheeled\ncmd_topic: /rover/cmd_vel  # gz\nmax_speed: 2\n"}))
        self.assertEqual((r["format"], r["label"], r["cmd_topic"], r["max_speed"]), ("sdf", "Field rover", "/rover/cmd_vel", 2.0))
        self.assertTrue(os.path.exists(os.path.join(os.path.dirname(r["file"]), "model.config")))
        self.assertIn(r["id"], [x["id"] for x in robots.list_all()])

    def test_install_urdf(self):
        self.assertEqual(robots.install(make_zip({"bot/urdf/bot.urdf": "<robot name='bot'/>"}))["format"], "urdf")

    def test_rejects_unsafe_or_bad_zips(self):
        for files, msg in [({"../evil.sdf": "x"}, "escapes"), ({"readme.txt": "x"}, "No .sdf"),
                           ({"m.sdf": "x", "robot.yaml": "cmd_topic: /a;rm -rf\n"}, "cmd_topic"),
                           ({"m.sdf": "x", "robot.yaml": "type: tank\n"}, "type")]:
            with self.assertRaisesRegex(ValueError, msg):
                robots.install(make_zip(files))
        self.assertEqual([d for d in os.listdir(f"{TMP}/robots") if not os.path.exists(f"{TMP}/robots/{d}/manifest.json")], [])


def scan_circle(x, y, yaw, ox, oy, r):
    """360-ray lidar against one round obstacle of radius r."""
    out = []
    for i in range(360):
        a = yaw - math.pi + i * 2 * math.pi / 360
        dx, dy = math.cos(a), math.sin(a)
        fx, fy = ox - x, oy - y
        tca = fx * dx + fy * dy
        d2 = fx * fx + fy * fy - tca * tca
        out.append(tca - math.sqrt(r * r - d2) if tca > 0 and d2 < r * r else math.inf)
    return out


def drive(ctl, steps=4000, dt=0.05, obstacle=None):
    """Kinematic stand-in for Gazebo: integrates the controller's commands."""
    x, y, z, yaw, t = 0.0, 0.0, 0.0, 0.0, 0.0
    for _ in range(steps):
        ctl.set_pose(x, y, z, yaw, t)
        if obstacle:
            ctl.set_scan(scan_circle(x, y, yaw, *obstacle, 0.4), -math.pi, 2 * math.pi / 360)
        vx, vz, wz = ctl.step(t)
        if not ctl.task and ctl.mode == "idle":
            break
        yaw += wz * dt
        x += math.cos(yaw) * vx * dt
        y += math.sin(yaw) * vx * dt
        z = max(0.0, z + vz * dt) if ctl.type == "drone" else z
        t += dt
        if obstacle:
            assert math.hypot(obstacle[0] - x, obstacle[1] - y) > 0.75, "drove into the obstacle"
    return x, y, z, yaw


class RobotTransform(unittest.TestCase):
    def test_finds_robot_with_and_without_bridge_names(self):
        def tfs(*names):
            return [SimpleNamespace(child_frame_id=n) for n in names]
        named = tfs("chassis", "robot")
        self.assertIs(robot_transform(named), named[1])  # Humble bridge keeps names
        unnamed = tfs("", "", "")
        self.assertIs(robot_transform(unnamed), unnamed[0])  # Jazzy bridge drops them
        self.assertIsNone(robot_transform(tfs("other")))
        self.assertIsNone(robot_transform([]))


class Navigation(unittest.TestCase):
    cfg = {"type": "wheeled", "lat": 46.8, "lon": -71.2, "elev": 20, "max_speed": 1.5}

    def test_goto_gps_goal(self):
        c = Controller(self.cfg)
        lat, lon = c.geo(30, 20)
        c.pose = (0, 0, 0, 0)
        c.command({"op": "goto", "lat": lat, "lon": lon}, 0)
        x, y, _, _ = drive(c)
        self.assertLess(math.hypot(x - 30, y - 20), 0.9)
        self.assertEqual(c.msg, "Arrived at goal")

    def test_obstacle_is_avoided(self):
        c = Controller(self.cfg)
        c.pose = (0, 0, 0, 0)
        c.command({"op": "goto", "lat": c.geo(20, 0)[0], "lon": c.geo(20, 0)[1]}, 0)
        x, y, _, _ = drive(c, obstacle=(8, 0))  # asserts it never gets within 0.75 m
        self.assertLess(math.hypot(x - 20, y), 0.9)

    def test_move_and_turn(self):
        c = Controller(self.cfg)
        c.set_pose(0, 0, 0, 0, 0)
        c.command({"op": "move", "value": 5}, 0)
        x, _, _, _ = drive(c)
        self.assertAlmostEqual(x, 5, delta=0.15)
        c.set_pose(0, 0, 0, 0, 0)
        c.command({"op": "turn", "value": 90}, 0)
        self.assertAlmostEqual(drive(c)[3], math.pi / 2, delta=0.05)

    def test_drone_climbs_then_flies(self):
        c = Controller({**self.cfg, "type": "drone", "max_speed": 3})
        c.pose = (0, 0, 0, 0)
        c.command({"op": "goto", "lat": c.geo(40, -10)[0], "lon": c.geo(40, -10)[1]}, 0)
        x, y, z, _ = drive(c)
        self.assertLess(math.hypot(x - 40, y + 10), 1.5)
        self.assertAlmostEqual(z, 10, delta=0.3)

    def test_teleop_overrides_and_deadman(self):
        c = Controller(self.cfg)
        c.pose = (0, 0, 0, 0)
        c.command({"op": "goto", "lat": 46.9, "lon": -71.2}, 0)
        c.set_teleop(1.0, 0, 0.5, 10.0)
        self.assertIsNone(c.task)
        self.assertEqual(c.step(10.1), (1.0, 0, 0.5))
        self.assertEqual(c.step(10.7), (0.0, 0.0, 0.0))  # deadman after 0.5 s

    def test_humanoid_gait_and_wave(self):
        c = Controller({**self.cfg, "type": "humanoid", "joints": ["l_hip", "r_hip", "l_knee", "r_knee", "l_shoulder", "r_shoulder"]})
        c.speed = 0.8
        legs = [c.joint_targets(t * 0.05, 0.05)["l_hip"] for t in range(40)]
        self.assertGreater(max(legs) - min(legs), 0.5)
        c.command({"op": "wave"}, 100)
        self.assertLess(c.joint_targets(101, 0.05)["r_shoulder"], -2)


class SimAndServer(unittest.TestCase):
    def test_prepare_writes_world_bridge_and_nav(self):
        fake_world()
        meta, robot, cmds, _ = sim.prepare("test_world", "drone")
        self.assertEqual(cmds[0][:3], ["gz", "sim", "-s"])
        bridge = json.load(open(f"{sim.RUN}/bridge.yaml"))
        topics = {b["ros_topic_name"]: b["gz_topic_name"] for b in bridge}
        self.assertEqual(topics["/robot/cmd_vel"], "/robot/gazebo/command/twist")
        self.assertIn("/robot/enable", topics)
        self.assertTrue(json.load(open(f"{sim.RUN}/nav.json"))["enable"])
        with self.assertRaisesRegex(ValueError, "Unknown world"):
            sim.prepare("../etc", "drone")

    def test_http_api(self):
        from http.server import ThreadingHTTPServer
        import server
        fake_world()
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        base = f"http://127.0.0.1:{httpd.server_port}"

        def call(method, path, body=None, headers=None):
            req = urllib.request.Request(base + path, method=method, data=body, headers=headers or {})
            try:
                with urllib.request.urlopen(req) as r:
                    return r.status, r.read()
            except urllib.error.HTTPError as e:
                return e.code, e.read()

        self.assertEqual(call("GET", "/api/info")[0], 200)
        self.assertIn("test_world", call("GET", "/api/worlds")[1].decode())
        self.assertEqual(len(call("GET", "/worlds/test_world/heights.bin")[1]), 257 * 257 * 4)
        self.assertEqual(call("GET", "/worlds/test_world/world.sdf")[0], 404)
        code, body = call("PUT", "/api/robots", open(make_zip({"r/model.sdf": "<sdf/>"}), "rb").read(), {"X-Filename": "r.zip"})
        self.assertEqual(code, 200, body)
        self.assertEqual(call("POST", "/api/world", b'{"lat": 95, "lon": 0}')[0], 400)
        code, body = call("POST", "/api/sim/start", json.dumps({"world": "test_world", "robot": "skid4"}).encode())
        self.assertEqual(code, 500)
        self.assertIn("not installed", json.loads(body)["error"])  # no Gazebo outside Docker
        httpd.shutdown()


if __name__ == "__main__":
    unittest.main()
