"""Drives the robot: manual teleop from the browser, GPS goals and text commands.

ROS interface (all std types, so any ROS tool can drive it too):
  sub /teleop/cmd_vel  geometry_msgs/Twist   manual control, 0.5 s deadman
  sub /nav/cmd         std_msgs/String JSON  {"op":"goto","lat":..,"lon":..} | move | turn | climb | stop | arms | wave | speed
  sub /sim/poses       tf2_msgs/TFMessage    ground-truth poses from Gazebo
  sub /scan            sensor_msgs/LaserScan obstacle stop
  pub <cmd topic>      geometry_msgs/Twist
  pub /nav/state       std_msgs/String JSON  pose, lat/lon, mode, goal distance (10 Hz)
Localisation is Gazebo ground truth; swap in robot_localization + /navsat for a real GPS stack.
"""
import json
import math
import sys
import time

M_PER_DEG = 111320.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def robot_transform(transforms):
    """The robot's transform, or None. Jazzy's ros_gz bridge drops all names; Gazebo lists models before links,
    and the robot is the only non-static model in our worlds, so it is then the first entry."""
    named = next((t for t in transforms if t.child_frame_id == "robot"), None)
    if named or not transforms or any(t.child_frame_id for t in transforms):
        return named
    return transforms[0]


class Controller:
    """Pure control logic, no ROS, so it can be tested on its own."""

    def __init__(self, cfg):
        self.type = cfg["type"]
        self.lat0, self.lon0, self.elev0 = cfg["lat"], cfg["lon"], cfg["elev"]
        self.vmax = float(cfg.get("max_speed", 1.0))
        self.joints = cfg.get("joints", [])
        self.pose = None  # x, y, z, yaw
        self.task = None
        self.front = self.left = self.right = math.inf
        self.teleop, self.teleop_t = (0.0, 0.0, 0.0), -1.0
        self.mode, self.msg = "idle", "Ready"
        self.phase, self.wave_until, self.arm_deg = 0.0, 0.0, 0.0
        self.speed, self._last = 0.0, None

    # geo
    def geo(self, x, y):
        return self.lat0 + y / M_PER_DEG, self.lon0 + x / (M_PER_DEG * math.cos(math.radians(self.lat0)))

    def enu(self, lat, lon):
        return (lon - self.lon0) * M_PER_DEG * math.cos(math.radians(self.lat0)), (lat - self.lat0) * M_PER_DEG

    # inputs
    def set_pose(self, x, y, z, yaw, t):
        if self._last:
            lx, ly, lz, lt = self._last
            if t > lt:
                self.speed = 0.7 * self.speed + 0.3 * math.dist((x, y, z), (lx, ly, lz)) / (t - lt)
        self._last = (x, y, z, t)
        self.pose = (x, y, z, yaw)

    def set_scan(self, ranges, amin, inc):
        sec = {"front": [], "left": [], "right": []}
        for i, r in enumerate(ranges):
            if not math.isfinite(r):
                continue
            a = wrap(amin + i * inc)
            if abs(a) < 0.5:
                sec["front"].append(r)
            elif 0.5 <= a < 1.8:
                sec["left"].append(r)
            elif -1.8 < a <= -0.5:
                sec["right"].append(r)
        self.front, self.left, self.right = (min(v, default=math.inf) for v in sec.values())

    def command(self, c, now):
        op = c.get("op")
        if op == "stop":
            self.task, self.msg = None, "Stopped"
        elif op == "speed":
            self.vmax = clamp(float(c["value"]), 0.1, 20)
            self.msg = f"Top speed {self.vmax:.1f} m/s"
        elif op == "goto":
            x, y = self.enu(float(c["lat"]), float(c["lon"]))
            alt = c.get("alt")
            self.task = {"op": "goto", "x": x, "y": y, "z": None if alt is None else float(alt) - self.elev0}
            self.msg = f"Going to {float(c['lat']):.6f}, {float(c['lon']):.6f}"
        elif op in ("move", "turn", "climb") and self.pose:
            x, y, z, yaw = self.pose
            v = float(c["value"])
            self.task = {"op": op, "v": v, "x0": x, "y0": y, "z": z + v, "yaw": wrap(yaw + math.radians(v))}
            self.msg = {"move": f"Moving {v:g} m", "turn": f"Turning {v:g}°", "climb": f"Climbing {v:g} m"}[op]
        elif op == "arms":
            self.arm_deg, self.msg = clamp(float(c["value"]), -170, 60), f"Arms to {c['value']}°"
        elif op == "wave":
            self.wave_until, self.msg = now + 4, "Waving"
        else:
            raise ValueError(f"Unknown or unready command: {op}")

    def set_teleop(self, lx, lz, az, now):
        self.teleop, self.teleop_t = (lx, lz, az), now
        if any(abs(v) > 1e-3 for v in self.teleop) and self.task:
            self.task, self.msg = None, "Manual control took over"

    # output: (vx, vz, wz)
    def step(self, now):
        if now - self.teleop_t < 0.5 and any(abs(v) > 1e-3 for v in self.teleop):
            self.mode = "manual"
            lx, lz, az = self.teleop
            v = clamp(lx, -self.vmax, self.vmax)
            if self.type != "drone" and v > 0 and self.front < 0.8:
                v, self.msg = 0.0, "Obstacle ahead: forward blocked"
            return v, clamp(lz, -2, 2), clamp(az, -1.5, 1.5)
        if not self.task or not self.pose:
            self.mode = "idle"
            return 0.0, 0.0, 0.0
        self.mode = "auto"
        x, y, z, yaw = self.pose
        t = self.task
        drone = self.type == "drone"
        if t["op"] == "turn":
            e = wrap(t["yaw"] - yaw)
            if abs(e) < 0.03:
                return self._done("Turn complete")
            return 0.0, 0.0, clamp(2.0 * e, -1.0, 1.0)
        if t["op"] == "climb":
            e = t["z"] - z
            if abs(e) < 0.2:
                return self._done("Altitude reached")
            return 0.0, clamp(0.8 * e, -1.5, 1.5), 0.0
        if t["op"] == "move":
            gone = math.hypot(x - t["x0"], y - t["y0"])
            if gone >= abs(t["v"]) - 0.05:
                return self._done(f"Moved {abs(t['v']):g} m")
            v = math.copysign(min(self.vmax * 0.6, 0.3 + abs(t["v"]) - gone), t["v"])
            if v > 0 and not drone and self.front < 1.0:
                return self._done("Obstacle ahead: move cancelled")
            return v, 0.0, 0.0
        # goto
        dx, dy = t["x"] - x, t["y"] - y
        d = math.hypot(dx, dy)
        vz = 0.0
        if drone:
            if t["z"] is None:
                t["z"] = z + 10.0  # cruise 10 m above where the trip started
            vz = clamp(0.8 * (t["z"] - z), -1.5, 1.5)
        if d < (1.5 if drone else 0.8):
            if drone and abs(vz) > 0.1:
                return 0.0, vz, 0.0
            return self._done("Arrived at goal")
        e = wrap(math.atan2(dy, dx) - yaw)
        w = clamp(1.6 * e, -1.0, 1.0)
        if drone and abs(t["z"] - z) > 3:
            return 0.0, vz, w  # get to altitude before flying over the field
        v = 0.0 if abs(e) > 0.6 else self.vmax * math.cos(e) * min(1.0, d / 4 + 0.2)
        if not drone:
            av = t.get("avoid")
            if self.front < 1.5 and (not av or av["x0"] is not None):
                # obstacle: turn toward the freer side, then drive past it before heading for the goal again
                av = t["avoid"] = {"side": 1 if self.left >= self.right else -1, "x0": None}
                self.msg = "Obstacle ahead, steering around"
            if av:
                if av["x0"] is None:
                    if self.front < 2.5:
                        return 0.0, 0.0, 0.8 * av["side"]
                    av["x0"] = (x, y)
                if math.dist((x, y), av["x0"]) < 2.5:
                    side = self.right if av["side"] > 0 else self.left  # the obstacle is on this side now
                    return min(self.vmax, 0.8), 0.0, 0.5 * av["side"] if side < 0.7 else 0.0
                del t["avoid"]
                self.msg = "Back on course"
        return v, vz, w

    def _done(self, msg):
        self.task, self.msg, self.mode = None, msg, "idle"
        return 0.0, 0.0, 0.0

    def joint_targets(self, now, dt):
        """Leg gait for the humanoid and arm poses for both humanoid types."""
        out = {}
        if self.type == "humanoid":
            self.phase += dt * 2 * math.pi * min(1.6, 0.4 + self.speed * 1.4) if self.speed > 0.05 else 0
            a = min(0.5, self.speed * 0.6)
            for side, off in (("l", 0), ("r", math.pi)):
                s = math.sin(self.phase + off)
                out[f"{side}_hip"] = a * s
                out[f"{side}_knee"] = max(0.0, 1.4 * a * math.sin(self.phase + off + 1.2))
        arm = math.radians(-self.arm_deg)
        for side in ("l", "r"):
            out[f"{side}_shoulder"] = arm
        if self.type == "humanoid" and self.speed > 0.05 and not self.arm_deg:
            out["l_shoulder"] = -0.4 * math.sin(self.phase)
            out["r_shoulder"] = 0.4 * math.sin(self.phase)
        if now < self.wave_until:
            out["r_shoulder"] = -2.6 + 0.35 * math.sin(now * 8)
        return {k: v for k, v in out.items() if k in self.joints}

    def state(self):
        s = {"mode": self.mode, "msg": self.msg, "type": self.type, "speed": round(self.speed, 2),
             "front": None if math.isinf(self.front) else round(self.front, 2)}
        if self.pose:
            x, y, z, yaw = self.pose
            lat, lon = self.geo(x, y)
            s.update(x=round(x, 3), y=round(y, 3), z=round(z, 3), yaw=round(yaw, 4), lat=lat, lon=lon, alt=round(self.elev0 + z, 2))
            if self.task and self.task["op"] == "goto":
                s["goal"] = dict(zip(("lat", "lon"), self.geo(self.task["x"], self.task["y"])))
                s["dist"] = round(math.hypot(self.task["x"] - x, self.task["y"] - y), 1)
        return s


def main(cfg_path):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, Float64, String
    from tf2_msgs.msg import TFMessage

    cfg = json.load(open(cfg_path))
    ctl = Controller(cfg)

    class Nav(Node):
        def __init__(self):
            super().__init__("field_navigator")
            self.cmd = self.create_publisher(Twist, cfg["cmd_ros_topic"], 10)
            self.st = self.create_publisher(String, "/nav/state", 10)
            self.jp = {j: self.create_publisher(Float64, f"/robot/joint/{j}/cmd_pos", 10) for j in ctl.joints}
            self.en = self.create_publisher(Bool, "/robot/enable", 10) if cfg.get("enable") else None
            self.create_subscription(TFMessage, "/sim/poses", self.on_poses, 10)
            self.create_subscription(LaserScan, "/scan", lambda m: ctl.set_scan(m.ranges, m.angle_min, m.angle_increment), 10)
            self.create_subscription(Twist, "/teleop/cmd_vel", lambda m: ctl.set_teleop(m.linear.x, m.linear.z, m.angular.z, time.monotonic()), 10)
            self.create_subscription(String, "/nav/cmd", self.on_cmd, 10)
            self.last, self.n = time.monotonic(), 0
            self.create_timer(0.05, self.tick)

        def on_poses(self, m):
            t = robot_transform(m.transforms)
            if t:
                q, p = t.transform.rotation, t.transform.translation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                ctl.set_pose(p.x, p.y, p.z, yaw, time.monotonic())

        def on_cmd(self, m):
            try:
                ctl.command(json.loads(m.data), time.monotonic())
            except Exception as e:
                ctl.msg = f"Command refused: {e}"

        def tick(self):
            now = time.monotonic()
            dt, self.last = now - self.last, now
            vx, vz, wz = ctl.step(now)
            tw = Twist()
            tw.linear.x, tw.linear.z, tw.angular.z = float(vx), float(vz), float(wz)
            self.cmd.publish(tw)
            for j, v in ctl.joint_targets(now, dt).items():
                self.jp[j].publish(Float64(data=float(v)))
            self.n += 1
            if self.en and self.n % 20 == 1:
                self.en.publish(Bool(data=True))
            if self.n % 2 == 0:
                self.st.publish(String(data=json.dumps(ctl.state())))

    rclpy.init()
    rclpy.spin(Nav())


if __name__ == "__main__":
    main(sys.argv[1])
