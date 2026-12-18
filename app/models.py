"""SDF for the built-in robots. Every robot is named "robot" and listens on fixed topics:
/robot/cmd_vel (Twist), /robot/joint/<name>/cmd_pos (Double), /robot/enable (drone)."""
from math import pi

BUILTIN = {
    "diff2": {"label": "2-wheel drive", "type": "wheeled", "about": "Differential drive with casters. Lidar, IMU, GPS.", "max_speed": 1.2},
    "skid4": {"label": "4-wheel drive", "type": "wheeled", "about": "Skid-steer rover for rough fields. Lidar, IMU, GPS.", "max_speed": 1.5},
    "semi_humanoid": {"label": "Semi-humanoid", "type": "semi_humanoid", "about": "Torso and arms on a 4-wheel base. Arms are posable.", "max_speed": 1.0},
    "humanoid": {"label": "Humanoid", "type": "humanoid", "about": "Animated walking body on a hidden wheeled base. Not balance-controlled walking.", "max_speed": 0.8},
    "drone": {"label": "Drone", "type": "drone", "about": "Quadcopter (Gazebo X3) with velocity control. Downloads from Gazebo Fuel on first run.", "max_speed": 3.0},
}

SENSORS = """
<sensor name="imu" type="imu"><always_on>1</always_on><update_rate>50</update_rate><topic>/imu</topic></sensor>
<sensor name="navsat" type="navsat"><always_on>1</always_on><update_rate>5</update_rate><topic>/navsat</topic></sensor>
<sensor name="lidar" type="gpu_lidar"><pose>{lx} 0 {lz} 0 0 0</pose><topic>/scan</topic><update_rate>10</update_rate><always_on>1</always_on><visualize>true</visualize>
 <lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
 <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical></scan>
 <range><min>0.35</min><max>20</max><resolution>0.01</resolution></range></lidar></sensor>"""


def inertia(m, x, y, z):
    return (f"<inertial><mass>{m}</mass><inertia><ixx>{m*(y*y+z*z)/12:.5f}</ixx><iyy>{m*(x*x+z*z)/12:.5f}</iyy>"
            f"<izz>{m*(x*x+y*y)/12:.5f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>")


def mat(rgb):
    return f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>"


def link(name, pose, geom, m, dims, rgb=None, collide=True, extra=""):
    vis = f'<visual name="v"><geometry>{geom}</geometry>{mat(rgb)}</visual>' if rgb else ""
    col = f'<collision name="c"><geometry>{geom}</geometry></collision>' if collide else ""
    return f'<link name="{name}"><pose>{pose}</pose>{inertia(m, *dims)}{col}{vis}{extra}</link>'


def box(x, y, z):
    return f"<box><size>{x} {y} {z}</size></box>"


def joint(name, kind, parent, child, axis="0 0 1", pose=None):
    p = f"<pose>{pose}</pose>" if pose else ""
    ax = f"<axis><xyz>{axis}</xyz></axis>" if kind == "revolute" else ""
    return f'<joint name="{name}" type="{kind}"><parent>{parent}</parent><child>{child}</child>{p}{ax}</joint>'


def wheel(name, x, y, r, w, visible=True):
    geom = f"<cylinder><radius>{r}</radius><length>{w}</length></cylinder>"
    return (link(name, f"{x} {y} {r} {-pi/2:.5f} 0 0", geom, 1.5, (r * 2, r * 2, w), "0.1 0.12 0.1" if visible else None)
            + joint(name + "_j", "revolute", "chassis", name))


def caster(x, r, z):
    # frictionless sphere collision on the chassis
    return (f'<collision name="caster{x}"><pose>{x} 0 {z} 0 0 0</pose><geometry><sphere><radius>{r}</radius></sphere></geometry>'
            "<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>")


def diff_drive(left, right, sep, r):
    l = "".join(f"<left_joint>{j}</left_joint>" for j in left)
    rr = "".join(f"<right_joint>{j}</right_joint>" for j in right)
    return (f'<plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">{l}{rr}'
            f"<wheel_separation>{sep}</wheel_separation><wheel_radius>{r}</wheel_radius><topic>/robot/cmd_vel</topic>"
            "<odom_publish_frequency>10</odom_publish_frequency><max_linear_acceleration>2</max_linear_acceleration></plugin>")


def pos_ctrl(j, p=80, d=4):
    return (f'<plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">'
            f"<joint_name>{j}</joint_name><topic>/robot/joint/{j}/cmd_pos</topic><p_gain>{p}</p_gain><d_gain>{d}</d_gain>"
            "<cmd_max>60</cmd_max><cmd_min>-60</cmd_min></plugin>")


def chassis(dims, z, m, rgb, extra="", lidar_z=0.3):
    sx, sy, sz = dims
    s = SENSORS.format(lx=sx / 2 - 0.1, lz=sz / 2 + lidar_z)
    return f'<link name="chassis"><pose>0 0 {z} 0 0 0</pose>{inertia(m, *dims)}<collision name="c"><geometry>{box(*dims)}</geometry></collision><visual name="v"><geometry>{box(*dims)}</geometry>{mat(rgb)}</visual>{extra}{s}</link>'


CREAM, GREEN, DARK = "0.95 0.92 0.85", "0.2 0.39 0.31", "0.08 0.12 0.09"


def diff2():
    r = 0.12
    body = chassis((0.5, 0.36, 0.14), r + 0.04, 8, CREAM, caster(0.2, 0.05, -0.11) + caster(-0.2, 0.05, -0.11))
    return body + wheel("left", 0, 0.22, r, 0.05) + wheel("right", 0, -0.22, r, 0.05) + diff_drive(["left_j"], ["right_j"], 0.44, r), []


def skid4(arms=False):
    r, track = 0.17, 0.62
    out = chassis((0.9, 0.5, 0.22), r + 0.08, 30, CREAM, lidar_z=1.1 if arms else 0.15)
    names = [("fl", 0.3, track / 2), ("rl", -0.3, track / 2), ("fr", 0.3, -track / 2), ("rr", -0.3, -track / 2)]
    out += "".join(wheel(n, x, y, r, 0.1) for n, x, y in names)
    out += diff_drive(["fl_j", "rl_j"], ["fr_j", "rr_j"], track, r)
    joints = []
    if arms:
        top = r + 0.08 + 0.11
        out += link("torso", f"0 0 {top+0.35} 0 0 0", box(0.3, 0.4, 0.7), 4, (0.3, 0.4, 0.7), GREEN, False)
        out += joint("torso_j", "fixed", "chassis", "torso")
        out += link("head", f"0 0 {top+0.85} 0 0 0", "<sphere><radius>0.14</radius></sphere>", 1, (0.28, 0.28, 0.28), CREAM, False)
        out += joint("head_j", "fixed", "torso", "head")
        arms, joints = arm_links("torso", top + 0.62, 0.27)
        out += arms
    return out, joints


def arm_links(parent, z, y):
    out, names = "", []
    for side, s in (("l", 1), ("r", -1)):
        n = f"{side}_shoulder"
        out += link(f"{side}_arm", f"0 {s*y} {z-0.25} 0 0 0", box(0.09, 0.09, 0.5), 0.8, (0.09, 0.09, 0.5), CREAM, False)
        out += joint(n, "revolute", parent, f"{side}_arm", "0 1 0", "0 0 0.25 0 0 0")
        out += pos_ctrl(n)
        names.append(n)
    return out, names


def humanoid():
    # hidden base: wheels + frictionless casters carry the body; the legs only animate
    r = 0.12
    base = (f'<link name="chassis"><pose>0 0 {r} 0 0 0</pose>{inertia(25, 0.3, 0.3, 0.1)}'
            f'<collision name="c"><geometry>{box(0.3, 0.3, 0.06)}</geometry></collision>'
            f'{caster(0.18, 0.06, -0.06)}{caster(-0.18, 0.06, -0.06)}{SENSORS.format(lx=0.12, lz=1.35)}</link>')
    out = base + wheel("left", 0, 0.17, r, 0.04, False) + wheel("right", 0, -0.17, r, 0.04, False)
    out += diff_drive(["left_j"], ["right_j"], 0.34, r)
    hip = 0.95
    out += link("pelvis", f"0 0 {hip} 0 0 0", box(0.22, 0.32, 0.14), 0.5, (0.22, 0.32, 0.14), GREEN, False)
    out += joint("pelvis_j", "fixed", "chassis", "pelvis")
    out += link("torso", f"0 0 {hip+0.33} 0 0 0", box(0.22, 0.38, 0.52), 1.5, (0.22, 0.38, 0.52), CREAM, False)
    out += joint("torso_j", "fixed", "pelvis", "torso")
    out += link("head", f"0 0 {hip+0.72} 0 0 0", "<sphere><radius>0.12</radius></sphere>", 0.4, (0.24, 0.24, 0.24), CREAM, False)
    out += joint("head_j", "fixed", "torso", "head")
    arms, names = arm_links("torso", hip + 0.55, 0.25)
    out += arms
    for side, s in (("l", 1), ("r", -1)):
        out += link(f"{side}_thigh", f"0 {s*0.09} {hip-0.25} 0 0 0", box(0.11, 0.11, 0.42), 0.4, (0.11, 0.11, 0.42), GREEN, False)
        out += joint(f"{side}_hip", "revolute", "pelvis", f"{side}_thigh", "0 1 0", "0 0 0.21 0 0 0") + pos_ctrl(f"{side}_hip", 40, 2)
        out += link(f"{side}_shin", f"0 {s*0.09} {hip-0.68} 0 0 0", box(0.1, 0.1, 0.42), 0.3, (0.1, 0.1, 0.42), CREAM, False)
        out += joint(f"{side}_knee", "revolute", f"{side}_thigh", f"{side}_shin", "0 1 0", "0 0 0.21 0 0 0") + pos_ctrl(f"{side}_knee", 30, 1.5)
        names += [f"{side}_hip", f"{side}_knee"]
    return out, names


DRONE_ROTORS = [(0, "ccw", 1), (1, "ccw", 1), (2, "cw", -1), (3, "cw", -1)]


def drone_include(pose):
    motors = "".join(
        f'<plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">'
        f"<robotNamespace>robot</robotNamespace><jointName>X3/rotor_{i}_joint</jointName><linkName>X3/rotor_{i}</linkName>"
        f"<turningDirection>{d}</turningDirection><timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>"
        "<maxRotVelocity>800.0</maxRotVelocity><motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant>"
        f"<commandSubTopic>gazebo/command/motor_speed</commandSubTopic><actuator_number>{i}</actuator_number>"
        "<rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>"
        f"<motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic><rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>"
        "<motorType>velocity</motorType></plugin>" for i, d, _ in DRONE_ROTORS)
    rotors = "".join(f"<rotor><jointName>X3/rotor_{i}_joint</jointName><forceConstant>8.54858e-06</forceConstant>"
                     f"<momentConstant>0.016</momentConstant><direction>{s}</direction></rotor>" for i, _, s in DRONE_ROTORS)
    ctrl = ('<plugin filename="gz-sim-multicopter-control-system" name="gz::sim::systems::MulticopterVelocityControl">'
            "<robotNamespace>robot</robotNamespace><commandSubTopic>gazebo/command/twist</commandSubTopic><enableSubTopic>enable</enableSubTopic>"
            "<comLinkName>X3/base_link</comLinkName><velocityGain>2.7 2.7 2.7</velocityGain><attitudeGain>2 3 0.15</attitudeGain>"
            "<angularRateGain>0.4 0.52 0.18</angularRateGain><maximumLinearAcceleration>2 2 2</maximumLinearAcceleration>"
            f"<rotorConfiguration>{rotors}</rotorConfiguration></plugin>")
    return (f"<include><uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/X3 UAV/4</uri><name>robot</name>"
            f"<pose>{pose}</pose>{motors}{ctrl}</include>")


def robot_xml(key, x, y, z):
    """Returns (sdf snippet for the world, joint names, gz twist topic)."""
    if key == "drone":
        return drone_include(f"{x} {y} {z+0.2} 0 0 0"), [], "/robot/gazebo/command/twist"
    body, joints = {"diff2": diff2, "skid4": skid4, "semi_humanoid": lambda: skid4(True), "humanoid": humanoid}[key]()
    return f'<model name="robot"><pose>{x} {y} {z+0.05} 0 0 0</pose>{body}</model>', joints, "/robot/cmd_vel"
