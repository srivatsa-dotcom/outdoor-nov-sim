"""Starts and stops one simulation: Gazebo server, ROS<->Gazebo bridge, navigator."""
import json
import os
import signal
import subprocess
import threading
import time

import numpy as np

import models
import robots
import terrain

DATA = os.environ.get("DATA", "/data")
DISTRO = os.environ.get("ROS_DISTRO", "unknown")
RUN = f"{DATA}/run/{DISTRO}"
LOG = f"{RUN}/sim.log"
_lock = threading.Lock()
_procs, _state = [], {"running": False}


def bridge_entries(robot, joints, gz_cmd):
    e = [("/clock", "/clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock", "GZ_TO_ROS"),
         ("/sim/poses", "/world/field/dynamic_pose/info", "tf2_msgs/msg/TFMessage", "gz.msgs.Pose_V", "GZ_TO_ROS"),
         ("/navsat", "/navsat", "sensor_msgs/msg/NavSatFix", "gz.msgs.NavSat", "GZ_TO_ROS"),
         ("/imu", "/imu", "sensor_msgs/msg/Imu", "gz.msgs.IMU", "GZ_TO_ROS"),
         ("/scan", "/scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan", "GZ_TO_ROS")]
    if robot.get("cmd_interface", "gz") == "gz":
        e.append(("/robot/cmd_vel", gz_cmd, "geometry_msgs/msg/Twist", "gz.msgs.Twist", "ROS_TO_GZ"))
    e += [(f"/robot/joint/{j}/cmd_pos",) * 2 + ("std_msgs/msg/Float64", "gz.msgs.Double", "ROS_TO_GZ") for j in joints]
    if robot["type"] == "drone":
        e.append(("/robot/enable", robot.get("enable_topic") or "/robot/enable", "std_msgs/msg/Bool", "gz.msgs.Boolean", "ROS_TO_GZ"))
    keys = ("ros_topic_name", "gz_topic_name", "ros_type_name", "gz_type_name", "direction")
    return [dict(zip(keys, x)) for x in e]


def prepare(world_id, robot_id):
    """Writes world.sdf, bridge.yaml and nav.json; returns the commands to run."""
    meta_path = f"{DATA}/worlds/{world_id}/meta.json"
    if "/" in world_id or not os.path.exists(meta_path):
        raise ValueError("Unknown world. Build the terrain first.")
    meta = json.load(open(meta_path))
    robot = robots.get(robot_id)
    if not robot:
        raise ValueError("Unknown robot")
    heights = np.fromfile(f"{DATA}/worlds/{world_id}/heights.bin", "<f4")
    bpath = f"{DATA}/worlds/{world_id}/buildings.json"
    sx, sy = terrain.free_spot(json.load(open(bpath))) if os.path.exists(bpath) else (0.0, 0.0)
    gz0 = terrain.height_at(meta, heights, sx, sy)
    spawn = []
    if robot["builtin"]:
        snippet, joints, gz_cmd = models.robot_xml(robot_id, sx, sy, gz0)
    else:
        joints = []
        gz_cmd = robot["cmd_topic"]
        z = gz0 + robot["spawn_z"]
        if robot["format"] == "sdf":
            snippet = f"<include><uri>{os.path.dirname(robot['file'])}</uri><name>robot</name><pose>{sx:.2f} {sy:.2f} {z:.3f} 0 0 0</pose></include>"
        else:
            snippet = ""
            spawn = ["ros2", "run", "ros_gz_sim", "create", "-world", "field", "-file", robot["file"], "-name", "robot", "-x", f"{sx:.2f}", "-y", f"{sy:.2f}", "-z", f"{z:.3f}"]
    os.makedirs(RUN, exist_ok=True)
    open(f"{RUN}/world.sdf", "w").write(terrain.world_sdf(meta, snippet))
    json.dump(bridge_entries(robot, joints, gz_cmd), open(f"{RUN}/bridge.yaml", "w"), indent=1)  # JSON is valid YAML
    nav = {"type": robot["type"], "lat": meta["lat"], "lon": meta["lon"], "elev": meta["min_elev"],
           "max_speed": robot.get("max_speed", 1.0), "joints": joints, "enable": robot["type"] == "drone",
           "cmd_ros_topic": robot["cmd_topic"] if robot.get("cmd_interface") == "ros" else "/robot/cmd_vel"}
    json.dump(nav, open(f"{RUN}/nav.json", "w"))
    cmds = [["gz", "sim", "-s", "-r", "--headless-rendering", f"{RUN}/world.sdf"]]
    if spawn:
        cmds.append(spawn)
    cmds += [["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args", "-p", f"config_file:={RUN}/bridge.yaml"],
             ["python3", os.path.join(os.path.dirname(__file__), "navigator.py"), f"{RUN}/nav.json"]]
    # uploaded meshes resolve as model://<top folder>/... or package://<top folder>/...
    res_path = ":".join(p for p in ["" if robot["builtin"] else f"{DATA}/robots/{robot_id}",
                                    os.environ.get("GZ_SIM_RESOURCE_PATH", "")] if p)
    return meta, robot, cmds, res_path


def start(world_id, robot_id):
    with _lock:
        _stop_locked()
        meta, robot, cmds, res_path = prepare(world_id, robot_id)
        env = dict(os.environ, GZ_SIM_RESOURCE_PATH=res_path)
        log = open(LOG, "w")
        try:
            for i, c in enumerate(cmds):
                log.write(f"$ {' '.join(c)}\n")
                log.flush()
                try:
                    _procs.append(subprocess.Popen(c, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True))
                except FileNotFoundError:
                    raise RuntimeError(f"'{c[0]}' is not installed here. Run the simulator inside its Docker container.")
                if i == 0:
                    time.sleep(3)  # let Gazebo load the world before spawning or bridging
                    if _procs[0].poll() is not None:
                        raise RuntimeError("Gazebo exited while loading the world. See the sim log.")
        except Exception:
            _stop_locked()
            raise
        _state.update(running=True, world=world_id, robot=robot_id, robot_type=robot["type"], started=time.time())
        return dict(_state)


def _stop_locked():
    for p in _procs:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
    deadline = time.time() + 5
    for p in _procs:
        try:
            p.wait(max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    _procs.clear()
    _state.clear()
    _state["running"] = False


def stop():
    with _lock:
        _stop_locked()


def status():
    with _lock:
        if _state.get("running") and any(p.poll() is not None for p in _procs):
            _state["warning"] = "A simulation process exited. See the sim log."
        return dict(_state)


def log_tail(n=80):
    try:
        return open(LOG, errors="replace").read().splitlines()[-n:]
    except FileNotFoundError:
        return []
