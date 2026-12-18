"""Built-in robot list and installing a user's robot from a zip.

A zip holds an SDF model (model.sdf, optional model.config) or a URDF, plus meshes, and
optionally robot.yaml:
  name: my_rover
  type: wheeled | drone | humanoid | semi_humanoid | other
  cmd_topic: /my_rover/cmd_vel     # Gazebo Twist topic the model's own plugin listens to
  cmd_interface: gz | ros          # 'ros' when a ROS controller (e.g. ros2_control) takes cmd_vel
  enable_topic: /my_drone/enable   # optional, Gazebo Boolean topic sent 'true' at start
  max_speed: 1.5
  spawn_z: 0.3
"""
import json
import os
import re
import shutil
import stat
import uuid
import zipfile

from models import BUILTIN

DATA = os.environ.get("DATA", "/data")
MAX_FILES, MAX_UNPACKED = 5000, 1 << 30
TYPES = {"wheeled", "drone", "humanoid", "semi_humanoid", "other"}
TOPIC = re.compile(r"^/[A-Za-z0-9_/]{1,120}$")


def _yaml(text):
    """robot.yaml is flat key: value pairs; parse that without needing PyYAML."""
    out = {}
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if ":" in line:
            k, v = line.split(":", 1)
            out[k.strip()] = v.strip().strip("'\"")
    return out


def _safe_extract(zf, dest):
    infos = zf.infolist()
    if len(infos) > MAX_FILES:
        raise ValueError(f"Zip has more than {MAX_FILES} files")
    if sum(i.file_size for i in infos) > MAX_UNPACKED:
        raise ValueError("Zip unpacks to more than 1 GB")
    root = os.path.realpath(dest)
    for i in infos:
        if stat.S_ISLNK(i.external_attr >> 16):
            raise ValueError(f"Zip contains a symlink: {i.filename}")
        target = os.path.realpath(os.path.join(dest, i.filename))
        if not target.startswith(root + os.sep) and target != root:
            raise ValueError(f"Zip entry escapes its folder: {i.filename}")
    zf.extractall(dest)


def _find(dest, pred):
    hits = []
    for d, _, files in os.walk(dest):
        hits += [os.path.join(d, f) for f in files if pred(f)]
    return sorted(hits, key=lambda p: (p.count(os.sep), p))


def install(zip_path, filename="robot.zip"):
    rid = uuid.uuid4().hex[:10]
    dest = f"{DATA}/robots/{rid}"
    os.makedirs(dest)
    try:
        with zipfile.ZipFile(zip_path) as zf:
            _safe_extract(zf, dest)
        man = {}
        ymls = _find(dest, lambda f: f in ("robot.yaml", "robot.yml"))
        if ymls:
            man = _yaml(open(ymls[0], encoding="utf-8", errors="replace").read())
        sdf = _find(dest, lambda f: f == "model.sdf") or _find(dest, lambda f: f.endswith(".sdf"))
        urdf = _find(dest, lambda f: f.endswith(".urdf"))
        if not sdf and not urdf:
            raise ValueError("No .sdf or .urdf file found in the zip")
        fmt, path = ("sdf", sdf[0]) if sdf else ("urdf", urdf[0])
        rtype = man.get("type", "wheeled")
        if rtype not in TYPES:
            raise ValueError(f"type must be one of {sorted(TYPES)}")
        robot = {
            "id": rid, "builtin": False, "format": fmt, "file": path,
            "label": re.sub(r"[^\w .-]", "", man.get("name") or os.path.splitext(filename)[0])[:60] or "My robot",
            "type": rtype, "about": f"Uploaded {fmt.upper()} robot",
            "cmd_topic": man.get("cmd_topic", "/robot/cmd_vel"),
            "cmd_interface": man.get("cmd_interface", "gz"),
            "enable_topic": man.get("enable_topic", ""),
            "max_speed": float(man.get("max_speed", 1.0)),
            "spawn_z": float(man.get("spawn_z", 0.3)),
        }
        for k in ("cmd_topic", "enable_topic"):
            if robot[k] and not TOPIC.match(robot[k]):
                raise ValueError(f"{k} must look like /name/cmd_vel")
        if robot["cmd_interface"] not in ("gz", "ros"):
            raise ValueError("cmd_interface must be gz or ros")
        if not (0 < robot["max_speed"] <= 20 and -1 <= robot["spawn_z"] <= 50):
            raise ValueError("max_speed must be 0–20 m/s and spawn_z -1–50 m")
        if fmt == "sdf" and not os.path.exists(os.path.join(os.path.dirname(path), "model.config")):
            open(os.path.join(os.path.dirname(path), "model.config"), "w").write(
                f'<?xml version="1.0"?><model><name>robot</name><version>1.0</version><sdf version="1.9">{os.path.basename(path)}</sdf></model>')
        json.dump(robot, open(f"{dest}/manifest.json", "w"))
        return robot
    except Exception:
        shutil.rmtree(dest, ignore_errors=True)
        raise


def list_all():
    out = [{"id": k, "builtin": True, **v} for k, v in BUILTIN.items()]
    root = f"{DATA}/robots"
    if os.path.isdir(root):
        for rid in sorted(os.listdir(root)):
            p = f"{root}/{rid}/manifest.json"
            if os.path.exists(p):
                out.append(json.load(open(p)))
    return out


def get(rid):
    return next((r for r in list_all() if r["id"] == rid), None)


def delete(rid):
    if not re.fullmatch(r"[0-9a-f]{10}", rid):
        raise ValueError("Unknown robot")
    shutil.rmtree(f"{DATA}/robots/{rid}", ignore_errors=True)
