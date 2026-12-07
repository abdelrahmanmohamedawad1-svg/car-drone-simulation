#!/usr/bin/env python3
"""Build the car-drone model and all worlds from robot_params.json.

  python3 build.py worlds    generate car_drone/model.sdf, worlds/*.sdf, flight_parameters.json
  python3 build.py plugins   compile plugins/build/*.so (needs gz-sim8 dev headers + g++)
  python3 build.py all       both
  python3 build.py info      print the robot summary (mass, thrust, hover, transform time)

Edit robot_params.json (never the generated .sdf files), then rebuild and restart Gazebo.
"""
import json
import math
import shlex
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORLDS = ROOT / "worlds"
PLUGINS = ROOT / "plugins"
P = json.loads((ROOT / "robot_params.json").read_text())
G = 9.81
PLUGIN_SOURCES = {
    "lidar_topic_fix/LidarTopicFix.cc": "libcar-drone-lidar-topic-fix.so",
    "altitude_control/AltitudeControl.cc": "libcar-drone-altitude-control.so",
    "flight_controller/FlightController.cc": "libcar-drone-flight-controller.so",
}
import os
SENSORS = os.environ.get("CAR_DRONE_NO_SENSORS") != "1"   # headless testing without a GPU


# ----------------------------------------------------------------- helpers
def v(x):
    """Value of a parameter that may be {"value": .., "source": ..}."""
    return x["value"] if isinstance(x, dict) and "value" in x else x


def fmt(x):
    if isinstance(x, float):
        return f"{x:.6g}"
    return str(x)


def sub(parent, tag, text=None, **attrs):
    el = ET.SubElement(parent, tag, {k: str(a) for k, a in attrs.items()})
    if text is not None:
        el.text = " ".join(fmt(t) for t in text) if isinstance(text, (list, tuple)) else fmt(text)
    return el


def pose(parent, xyz=(0, 0, 0), rpy=(0, 0, 0), relative_to=None):
    attrs = {"relative_to": relative_to} if relative_to else {}
    return sub(parent, "pose", list(xyz) + list(rpy), **attrs)


def material(parent, rgb):
    m = sub(parent, "material")
    sub(m, "ambient", list(rgb) + [1])
    sub(m, "diffuse", list(rgb) + [1])


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return [[1, 0, 0], [0, c, -s], [0, s, c]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def matvec(a, x):
    return [sum(a[i][k] * x[k] for k in range(3)) for i in range(3)]


def rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def mat_to_rpy(m):
    p = math.asin(max(-1.0, min(1.0, -m[2][0])))
    if abs(math.cos(p)) > 1e-9:
        return math.atan2(m[2][1], m[2][2]), p, math.atan2(m[1][0], m[0][0])
    return math.atan2(-m[1][2], m[1][1]), p, 0.0


def box_inertia(m, s):
    a, b, c = s
    return [m * (b * b + c * c) / 12, m * (a * a + c * c) / 12, m * (a * a + b * b) / 12]


def composite(parts):
    """parts: [(mass, pos, size)] -> mass, com, [ixx, iyy, izz, ixy, ixz, iyz] about com."""
    M = sum(p[0] for p in parts)
    com = [sum(p[0] * p[1][i] for p in parts) / M for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for m, pos, size in parts:
        ib = box_inertia(m, size)
        d = [pos[i] - com[i] for i in range(3)]
        dd = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += (ib[i] if i == j else 0) + m * ((dd if i == j else 0) - d[i] * d[j])
    return M, com, [I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2]]


def inertial(link, mass, com=(0, 0, 0), I=None):
    el = sub(link, "inertial")
    pose(el, com)
    sub(el, "mass", mass)
    I = I or [1e-6, 1e-6, 1e-6, 0, 0, 0]
    t = sub(el, "inertia")
    for k, val in zip(["ixx", "iyy", "izz", "ixy", "ixz", "iyz"], I):
        sub(t, k, val)


def noise(parent, std):
    """IMU / air-pressure style: <noise type="gaussian">."""
    n = sub(parent, "noise", type="gaussian")
    sub(n, "mean", 0)
    sub(n, "stddev", std)


def lidar_noise(parent, std):
    """LiDAR style: <noise><type>gaussian</type>...</noise>."""
    n = sub(parent, "noise")
    sub(n, "type", "gaussian")
    sub(n, "mean", 0)
    sub(n, "stddev", std)


# ----------------------------------------------------------- derived values
def derived():
    pr = P["propulsion"]
    D = v(pr["propeller"]["diameter_m"])
    Ct, Cp, rho = v(pr["thrust_coefficient_Ct"]), v(pr["power_coefficient_Cp"]), pr["air_density_kg_m3"]
    k = Ct * rho * D ** 4 / (4 * math.pi ** 2)            # N per (rad/s)^2
    moment = Cp * D / (2 * math.pi * Ct)                  # m (torque / thrust)
    volts = v(pr["battery"]["cells"]) * pr["battery"]["nominal_cell_voltage_V"]
    wmax = v(pr["motor"]["kv_rpm_per_V"]) * volts * v(pr["loaded_speed_fraction"]) * 2 * math.pi / 60
    tr = P["transformation"]
    act = tr["actuator"]
    t_transform = v(act["stroke_m"]) / v(act["speed_m_s"])
    tilt_speed = tr["tilt_angle_rad"] / t_transform
    tilt_torque = v(act["force_N"]) * v(tr["lever_arm_m"])
    return dict(k=k, moment=moment, wmax=wmax, volts=volts, t_transform=t_transform,
                tilt_speed=tilt_speed, tilt_torque=tilt_torque)


def link_parts(link):
    """Mass parts (mass, pos, size) per link, in that link's own frame."""
    c, pods = P["chassis"], P["pods"]
    if link == "base_link":
        parts = [(v(c["structure_mass_kg"]), [0, 0, 0], c["size_m"])]
        key = "base_link"
    else:
        parts = [(v(pods["structure_mass_kg"]), [0, 0, 0], pods["collision_size_m"])]
        key = "pod"
    parts += [(p["mass_kg"], p["pos_m"], p["size_m"]) for p in P["components"] if p["link"] == key]
    return parts


def link_inertial(link):
    ov = P["inertial_override"].get(link)
    if ov:
        return ov["mass"], ov["com"], ov["inertia"]
    return composite(link_parts(link))


def total_mass():
    pr, gd = P["propulsion"], P["ground_drive"]
    m = link_inertial("base_link")[0] + link_inertial("left_pod")[0] + link_inertial("right_pod")[0]
    n_links = 3 + sum(1 for k in ("optical_flow", "rangefinder") if P["sensors"][k].get("enabled", True))
    m += 4 * v(pr["propeller"]["mass_kg"]) + 4 * v(gd["wheel_mass_kg"]) + n_links * 0.001  # sensor links
    return m


def drone_mode_body():
    """Whole robot in drone mode (pods unfolded): mass, CoG, inertia about CoG, rotor positions."""
    pr, gd, rot = P["propulsion"], P["ground_drive"], P["rotors"]
    y0 = P["pods"]["y_offset_m"]
    parts = list(link_parts("base_link"))
    for side, sy in (("left", 1), ("right", -1)):
        tilt = sy * P["transformation"]["tilt_angle_rad"]
        R = rot_x(tilt)
        for (m, pos, size) in link_parts(f"{side}_pod"):
            parts.append((m, [pos[0], sy * y0 + pos[1], pos[2]], size))   # drone-mode pod frame = model frame
        for sx in (1, -1):
            D = v(pr["propeller"]["diameter_m"])
            parts.append((v(pr["propeller"]["mass_kg"]), [sx * rot["x_offset_m"], sy * y0, rot["height_on_pod_m"]], [D, D, 0.006]))
            off = matvec(R, [sx * gd["wheel_x_m"], 0, gd["wheel_z_m"]])
            rw = v(gd["wheel_radius_m"])
            parts.append((v(gd["wheel_mass_kg"]), [off[0], sy * y0 + off[1], off[2]], [2 * rw, 2 * rw, gd["wheel_width_m"]]))
    M, com, I = composite(parts)
    rotors = {}
    for side, sy in (("left", 1), ("right", -1)):
        for pn, sx in (("front", 1), ("rear", -1)):
            rotors[f"{side}_{pn}"] = (sx * rot["x_offset_m"] - com[0], sy * y0 - com[1])
    return M, com, I, rotors


def add_flight_controller(model):
    d = derived()
    FC = P["flight_controller"]
    M, com, I, rotors = drone_mode_body()
    fc = sub(model, "plugin", filename="libcar-drone-flight-controller.so", name="car_drone::FlightController")
    vals = [("base_link", "base_link"), ("mass", total_mass()), ("motor_constant", d["k"]),
            ("moment_constant", d["moment"]), ("max_rot_velocity", d["wmax"]),
            ("idle_rot_velocity", FC["idle_speed_fraction"] * d["wmax"]),
            ("ixx", I[0]), ("iyy", I[1]), ("izz", I[2])]
    short = {"left_front": "lf", "left_rear": "lr", "right_front": "rf", "right_rear": "rr"}
    for rn, (x, y) in rotors.items():
        spin = -1 if P["rotors"]["spin_direction"][rn] == "ccw" else 1
        vals += [(f"rotor_{short[rn]}_x", x), (f"rotor_{short[rn]}_y", y), (f"rotor_{short[rn]}_spin", spin)]
    vals += [("max_angle", FC["max_angle_rad"]), ("max_rate", FC["max_rate_rad_s"]),
             ("max_yaw_rate", FC["max_yaw_rate_rad_s"]), ("max_climb", FC["max_climb_m_s"]),
             ("command_timeout", FC["command_timeout_s"]), ("min_tilt_to_arm", FC["min_tilt_to_arm_rad"])]
    for key in ("k_angle", "kp_rp", "ki_rp", "kd_rp", "i_rate_max", "kp_y", "ki_y",
                "kp_z", "kp_vz", "ki_vz", "i_vz_max", "max_acc", "zref_lead"):
        vals.append((key, FC[key]))
    for key, val in vals:
        sub(fc, key, val)
    return fc


# ------------------------------------------------------------------ the model
def build_model(parent, mode, name="car_drone", fc=False):
    """mode: 'free' | 'fixed' | 'guided' (drone-locked on a vertical rail) | 'drone' (drone-locked, free)."""
    d = derived()
    c, pods, rot, gd, pr, S = P["chassis"], P["pods"], P["rotors"], P["ground_drive"], P["propulsion"], P["sensors"]
    model = sub(parent, "model", name=name)
    sub(model, "self_collide", "false")
    z0 = {"free": c["height_above_ground_m"], "fixed": c["fixed_stand_height_m"], "guided": 0.10, "drone": 0.06}[mode]
    pose(model, (0, 0, z0))
    drone_locked = mode in ("guided", "drone")

    # --- chassis
    base = sub(model, "link", name="base_link")
    m, com, I = link_inertial("base_link")
    inertial(base, m, com, I)
    vis = sub(base, "visual", name="chassis")
    sub(sub(sub(vis, "geometry"), "mesh"), "uri", "model://car_drone/meshes/chassis.stl")
    material(vis, (.15, .25, .4))
    col = sub(base, "collision", name="collision")
    sub(sub(sub(col, "geometry"), "box"), "size", c["size_m"])
    for side, sy in (("left", 1), ("right", -1)):
        mv = sub(base, "visual", name=f"{side}_mount")
        pose(mv, (0, sy * 0.15, 0))
        sub(sub(sub(mv, "geometry"), "box"), "size", [0.035, 0.15, 0.025])

    # --- pods, rotors, drive wheels
    y0 = pods["y_offset_m"]
    for side, sy in (("left", 1), ("right", -1)):
        car_roll = -sy * math.pi / 2           # left -90 deg, right +90 deg (pod local z points outward)
        tilt = sy * P["transformation"]["tilt_angle_rad"] if drone_locked else 0.0
        roll = car_roll + tilt
        pod = sub(model, "link", name=f"{side}_pod")
        pose(pod, (0, sy * y0, 0), (roll, 0, 0))
        m, com, I = link_inertial(f"{side}_pod")
        inertial(pod, m, com, I)
        vis = sub(pod, "visual", name="tracked_side")
        sub(sub(sub(vis, "geometry"), "mesh"), "uri", "model://car_drone/meshes/tracked_side.stl")
        material(vis, (.18, .18, .2))
        col = sub(pod, "collision", name="collision")
        sub(sub(sub(col, "geometry"), "box"), "size", pods["collision_size_m"])

        j = sub(model, "joint", name=f"{side}_tilt_joint", type="fixed" if drone_locked else "revolute")
        sub(j, "parent", "base_link")
        sub(j, "child", f"{side}_pod")
        if not drone_locked:
            ax = sub(j, "axis")
            sub(ax, "xyz", [sy, 0, 0])          # mirrored axes: +angle unfolds both pods
            lim = sub(ax, "limit")
            sub(lim, "lower", 0)
            sub(lim, "upper", P["transformation"]["tilt_angle_rad"])
            sub(lim, "effort", d["tilt_torque"])
            sub(lim, "velocity", 1.0)
            sub(sub(ax, "dynamics"), "damping", 0.05)
            # Linear actuator: position command on /car_drone/tilt (rad), force PID limited to the
            # actuator torque (same control as the original tested model). robot.py ramps the target
            # at the actuator speed so the pods move like the real mechanism (~10 s).
            # High P gain: a real linear actuator pushes with its FULL force until it reaches the
            # position. With the old p_gain 12 the torque was only 12 x error, so near car mode
            # (where the pods must lift the whole robot off its chassis) it fell to ~8.6 N·m at
            # 41 deg and the pods stalled there. 150 gives the full 9.4 N·m beyond ~3.6 deg error.
            pc = sub(model, "plugin", filename="gz-sim-joint-position-controller-system",
                     name="gz::sim::systems::JointPositionController")
            sub(pc, "joint_name", f"{side}_tilt_joint")
            sub(pc, "topic", "/car_drone/tilt")
            sub(pc, "p_gain", 150)
            sub(pc, "i_gain", 0)
            sub(pc, "d_gain", 2)
            sub(pc, "cmd_max", d["tilt_torque"])
            sub(pc, "cmd_min", -d["tilt_torque"])
            sub(pc, "initial_position", 0)

        # rotors (relative to the pod, so they follow the pod tilt)
        D = v(pr["propeller"]["diameter_m"])
        mp = v(pr["propeller"]["mass_kg"])
        r = D / 2
        for pos_name, sx in (("front", 1), ("rear", -1)):
            rn = f"{side}_{pos_name}"
            rl = sub(model, "link", name=f"{rn}_propeller")
            pose(rl, (sx * rot["x_offset_m"], 0, rot["height_on_pod_m"]), relative_to=f"{side}_pod")
            inertial(rl, mp, (0, 0, 0), [mp * r * r / 4, mp * r * r / 4, mp * r * r / 2, 0, 0, 0])
            vis = sub(rl, "visual", name="propeller")
            mesh = sub(sub(vis, "geometry"), "mesh")
            sub(mesh, "uri", "model://car_drone/meshes/propeller.stl")
            s = v(rot["visual_scale"])
            sub(mesh, "scale", [s, s, 1])
            material(vis, (.9, .35, .08) if pos_name == "front" else (.1, .7, .8))
            pj = sub(model, "joint", name=f"{rn}_propeller_joint", type="revolute")
            sub(pj, "parent", f"{side}_pod")
            sub(pj, "child", f"{rn}_propeller")
            ax = sub(pj, "axis")
            sub(ax, "xyz", [0, 0, 1])
            lim = sub(ax, "limit")
            sub(lim, "lower", -1e16)
            sub(lim, "upper", 1e16)
            sub(lim, "effort", 1)
            sub(lim, "velocity", 200)
            sub(sub(ax, "dynamics"), "damping", 0.0001)

        # hidden drive wheels (track approximation), attached to the pod
        R_pod_tilt = rot_x(tilt)
        for pos_name, sx in (("front", 1), ("rear", -1)):
            off = matvec(R_pod_tilt, [sx * gd["wheel_x_m"], 0, gd["wheel_z_m"]])
            wpos = [off[0], sy * y0 + off[1], off[2]]
            wrpy = mat_to_rpy(matmul(R_pod_tilt, rpy_to_mat(-math.pi / 2, 0, 0)))
            wl = sub(model, "link", name=f"{side}_{pos_name}_drive")
            pose(wl, wpos, wrpy)
            mw, rw, ww = v(gd["wheel_mass_kg"]), v(gd["wheel_radius_m"]), gd["wheel_width_m"]
            ixx = mw * (3 * rw * rw + ww * ww) / 12
            inertial(wl, mw, (0, 0, 0), [ixx, ixx, mw * rw * rw / 2, 0, 0, 0])
            col = sub(wl, "collision", name=f"{side}_{pos_name}_drive_collision")
            cyl = sub(sub(col, "geometry"), "cylinder")
            sub(cyl, "radius", rw)
            sub(cyl, "length", ww)
            ode = sub(sub(sub(col, "surface"), "friction"), "ode")
            sub(ode, "mu", gd["friction_mu"])
            sub(ode, "mu2", gd["friction_mu"])
            wj = sub(model, "joint", name=f"{side}_{pos_name}_drive_joint", type="revolute")
            sub(wj, "parent", f"{side}_pod")
            sub(wj, "child", f"{side}_{pos_name}_drive")
            ax = sub(wj, "axis")
            sub(ax, "xyz", [0, 0, 1])
            lim = sub(ax, "limit")
            sub(lim, "lower", -1e16)
            sub(lim, "upper", 1e16)
            sub(lim, "effort", 10)
            sub(lim, "velocity", 30)

    # --- sensors (each on a small fixed link; their real mass is in base_link components)
    def sensor_link(lname, xyz):
        l = sub(model, "link", name=lname)
        pose(l, xyz, relative_to="base_link")
        inertial(l, 0.001)
        jj = sub(model, "joint", name=f"{lname}_mount_joint", type="fixed")
        sub(jj, "parent", "base_link")
        sub(jj, "child", lname)
        return l

    if SENSORS:
        # 2D LiDAR - RPLIDAR A1M8
        L = S["lidar"]
        ll = sensor_link("lidar_link", L["mount_m"])
        vis = sub(ll, "visual", name="lidar_housing")
        cyl = sub(sub(vis, "geometry"), "cylinder")
        sub(cyl, "radius", 0.035)
        sub(cyl, "length", 0.03)
        material(vis, (.12, .12, .12))
        vis = sub(ll, "visual", name="lidar_window")
        pose(vis, (0, 0, .012))
        cyl = sub(sub(vis, "geometry"), "cylinder")
        sub(cyl, "radius", 0.036)
        sub(cyl, "length", 0.008)
        material(vis, (.85, .15, .1))
        s = sub(ll, "sensor", name="lidar_2d", type="gpu_lidar")
        pose(s, (0, 0, .018))
        sub(s, "always_on", "true")
        sub(s, "update_rate", v(L["rate_hz"]))
        sub(s, "visualize", "true")
        sub(s, "topic", "/car_drone/lidar/scan")
        lid = sub(s, "lidar")
        h = sub(sub(lid, "scan"), "horizontal")
        sub(h, "samples", v(L["samples"]))
        sub(h, "resolution", 1)
        sub(h, "min_angle", -math.pi)
        sub(h, "max_angle", math.pi)
        vt = sub(lid.find("scan"), "vertical")
        sub(vt, "samples", 1)
        sub(vt, "resolution", 1)
        sub(vt, "min_angle", 0)
        sub(vt, "max_angle", 0)
        rg = sub(lid, "range")
        sub(rg, "min", L["min_range_m"])
        sub(rg, "max", L["max_range_m"])
        sub(rg, "resolution", 0.01)
        lidar_noise(lid, L["noise_std_m"])

        # RealSense D435i - depth + color + IMU
        C = S["depth_camera"]
        cl = sensor_link("d435i_link", C["mount_m"])
        vis = sub(cl, "visual", name="d435i_body")
        sub(sub(sub(vis, "geometry"), "box"), "size", [0.025, 0.09, 0.025])
        material(vis, (.6, .6, .62))
        s = sub(cl, "sensor", name="d435i_rgbd", type="rgbd_camera")
        sub(s, "always_on", "true")
        sub(s, "update_rate", C["rate_hz"])
        sub(s, "topic", "/car_drone/d435i")
        cam = sub(s, "camera")
        sub(cam, "horizontal_fov", math.radians(v(C["hfov_deg"])))
        sub(cam, "optical_frame_id", "d435i_optical_frame")
        img = sub(cam, "image")
        sub(img, "width", C["width"])
        sub(img, "height", C["height"])
        sub(img, "format", "R8G8B8")
        clip = sub(cam, "clip")
        sub(clip, "near", v(C["near_m"]))
        sub(clip, "far", C["far_m"])
        fr = sub(model, "frame", name="d435i_optical_frame", attached_to="d435i_link")
        pose(fr, (0, 0, 0), (-math.pi / 2, 0, -math.pi / 2))
        CI = S["camera_imu"]
        s = sub(cl, "sensor", name="d435i_imu", type="imu")
        sub(s, "always_on", "true")
        sub(s, "update_rate", CI["rate_hz"])
        sub(s, "topic", "/car_drone/d435i/imu")
        imu = sub(s, "imu")
        for grp, std in (("angular_velocity", CI["gyro_noise"]), ("linear_acceleration", CI["accel_noise"])):
            g = sub(imu, grp)
            for a in "xyz":
                noise(sub(g, a), std)

        # Flight controller IMU + barometer (SpeedyBee F7 V3)
        F, B = S["fc_imu"], S["barometer"]
        fl = sensor_link("fc_link", F["mount_m"])
        vis = sub(fl, "visual", name="fc_board")
        sub(sub(sub(vis, "geometry"), "box"), "size", [0.04, 0.04, 0.012])
        material(vis, (.05, .45, .15))
        s = sub(fl, "sensor", name="fc_imu", type="imu")
        sub(s, "always_on", "true")
        sub(s, "update_rate", F["rate_hz"])
        sub(s, "topic", "/car_drone/fc/imu")
        imu = sub(s, "imu")
        for grp, std in (("angular_velocity", F["gyro_noise"]), ("linear_acceleration", F["accel_noise"])):
            g = sub(imu, grp)
            for a in "xyz":
                noise(sub(g, a), std)
        s = sub(fl, "sensor", name="fc_baro", type="air_pressure")
        sub(s, "always_on", "true")
        sub(s, "update_rate", B["rate_hz"])
        sub(s, "topic", "/car_drone/fc/air_pressure")
        ap = sub(s, "air_pressure")
        sub(ap, "reference_altitude", 0)
        noise(sub(ap, "pressure"), B["noise_pa"])

        # Downward optical-flow camera + rangefinder (placeholders until models are chosen)
        O, R = S["optical_flow"], S["rangefinder"]
        if O.get("enabled", True):
            ol = sensor_link("flow_link", O["mount_m"])
            vis = sub(ol, "visual", name="flow_board")
            sub(sub(sub(vis, "geometry"), "box"), "size", [0.03, 0.03, 0.01])
            material(vis, (.5, .1, .5))
            s = sub(ol, "sensor", name="flow_camera", type="camera")
            pose(s, (0, 0, -0.006), (0, math.pi / 2, 0))     # looks straight down
            sub(s, "always_on", "true")
            sub(s, "update_rate", O["rate_hz"])
            sub(s, "topic", "/car_drone/flow/image")
            cam = sub(s, "camera")
            sub(cam, "horizontal_fov", math.radians(O["hfov_deg"]))
            img = sub(cam, "image")
            sub(img, "width", O["width"])
            sub(img, "height", O["height"])
            sub(img, "format", "L8")
            clip = sub(cam, "clip")
            sub(clip, "near", 0.02)
            sub(clip, "far", 20)
        if R.get("enabled", True):
            rl = sensor_link("rangefinder_link", R["mount_m"])
            s = sub(rl, "sensor", name="rangefinder", type="gpu_lidar")
            pose(s, (0, 0, -0.006), (0, math.pi / 2, 0))
            sub(s, "always_on", "true")
            sub(s, "update_rate", R["rate_hz"])
            sub(s, "topic", "/car_drone/rangefinder")
            lid = sub(s, "lidar")
            sc = sub(lid, "scan")
            for ax_name in ("horizontal", "vertical"):
                a = sub(sc, ax_name)
                sub(a, "samples", 1)
                sub(a, "resolution", 1)
                sub(a, "min_angle", 0)
                sub(a, "max_angle", 0)
            rg = sub(lid, "range")
            sub(rg, "min", R["min_range_m"])
            sub(rg, "max", R["max_range_m"])
            sub(rg, "resolution", 0.005)
            lidar_noise(lid, R["noise_std_m"])

    # --- actuator plugins
    if SENSORS:
        sub(model, "plugin", filename="libcar-drone-lidar-topic-fix.so", name="car_drone::LidarTopicFix")
    for side in ("left", "right"):
        jc = sub(model, "plugin", filename="gz-sim-joint-controller-system", name="gz::sim::systems::JointController")
        sub(jc, "joint_name", f"{side}_front_drive_joint")
        sub(jc, "joint_name", f"{side}_rear_drive_joint")
        sub(jc, "topic", f"/car_drone/{side}_wheel_speed")
        sub(jc, "initial_velocity", 0)
    for i, rn in enumerate(rot["order"]):
        mm = sub(model, "plugin", filename="gz-sim-multicopter-motor-model-system",
                 name="gz::sim::systems::MulticopterMotorModel")
        for key, val in (("robotNamespace", "car_drone"), ("jointName", f"{rn}_propeller_joint"),
                         ("linkName", f"{rn}_propeller"), ("turningDirection", rot["spin_direction"][rn]),
                         ("actuator_number", i), ("motorType", "velocity"),
                         ("commandSubTopic", "flight/motor_speed"), ("motorConstant", d["k"]),
                         ("momentConstant", d["moment"]), ("maxRotVelocity", d["wmax"]),
                         ("timeConstantUp", v(pr["time_constant_up_s"])),
                         ("timeConstantDown", v(pr["time_constant_down_s"])),
                         ("rotorVelocitySlowdownSim", pr["visual_slowdown"]),
                         ("rotorDragCoefficient", pr["rotor_drag_coefficient"]),
                         ("rollingMomentCoefficient", pr["rolling_moment_coefficient"])):
            sub(mm, key, val)
    js = sub(model, "plugin", filename="gz-sim-joint-state-publisher-system", name="gz::sim::systems::JointStatePublisher")
    sub(js, "topic", "/car_drone/joint_states")
    for side in ("left", "right"):
        if not drone_locked:
            sub(js, "joint_name", f"{side}_tilt_joint")
        for pn in ("front", "rear"):
            sub(js, "joint_name", f"{side}_{pn}_propeller_joint")
    ws = sub(model, "plugin", filename="gz-sim-joint-state-publisher-system", name="gz::sim::systems::JointStatePublisher")
    sub(ws, "topic", "/car_drone/wheel_states")
    for side in ("left", "right"):
        for pn in ("front", "rear"):
            sub(ws, "joint_name", f"{side}_{pn}_drive_joint")
    od = sub(model, "plugin", filename="gz-sim-odometry-publisher-system", name="gz::sim::systems::OdometryPublisher")
    sub(od, "odom_frame", "odom")
    sub(od, "robot_base_frame", "base_link")
    sub(od, "odom_topic", "/car_drone/odometry")
    sub(od, "odom_publish_frequency", 30)
    sub(od, "dimensions", 3)

    if fc:
        add_flight_controller(model)

    # --- test fixtures
    if mode == "fixed":
        j = sub(model, "joint", name="test_stand_joint", type="fixed")
        sub(j, "parent", "world")
        sub(j, "child", "base_link")
    if mode == "guided":
        j = sub(model, "joint", name="vertical_test_guide", type="prismatic")
        sub(j, "parent", "world")
        sub(j, "child", "base_link")
        ax = sub(j, "axis")
        sub(ax, "xyz", [0, 0, 1])
        lim = sub(ax, "limit")
        for key, val in (("lower", 0), ("upper", 2), ("effort", 1000), ("velocity", 5)):
            sub(lim, key, val)
    return model


# ------------------------------------------------------------------ worlds
APARTMENT_DIR = ROOT.parent / "apartment_env"
APARTMENT_START = (1.2, 3.3, 0.0)      # living room, facing east (x, y, yaw rad)


def apartment_lights():
    """Ceiling-light positions and wall height from ../apartment_env/build_apartment.py."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("apt", APARTMENT_DIR / "build_apartment.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m.LIGHTS, m.WALL_H


def world(name, mode, extras=(), altitude=False, fc=False, apartment=False):
    sdf = ET.Element("sdf", version="1.9")
    w = sub(sdf, "world", name=name)
    ph = sub(w, "physics", name="physics", type="ignored")
    sub(ph, "max_step_size", 0.001)
    sub(ph, "real_time_factor", 1)
    sub(w, "gravity", [0, 0, -G])
    for fn, nm in (("gz-sim-physics-system", "Physics"), ("gz-sim-user-commands-system", "UserCommands"),
                   ("gz-sim-scene-broadcaster-system", "SceneBroadcaster"), ("gz-sim-imu-system", "Imu"),
                   ("gz-sim-air-pressure-system", "AirPressure")):
        sub(w, "plugin", filename=fn, name=f"gz::sim::systems::{nm}")
    se = sub(w, "plugin", filename="gz-sim-sensors-system", name="gz::sim::systems::Sensors")
    sub(se, "render_engine", "ogre2")
    light = sub(w, "light", name="sun", type="directional")
    pose(light, (0, 0, 10))
    sub(light, "direction", [-.5, .2, -1])
    sub(light, "diffuse", [1, 1, 1, 1])
    ground = sub(w, "model", name="ground")
    sub(ground, "static", "true")
    gl = sub(ground, "link", name="ground_link")
    for kind in ("visual", "collision"):
        el = sub(gl, kind, name=f"ground_{kind}")
        pl = sub(sub(el, "geometry"), "plane")
        sub(pl, "normal", [0, 0, 1])
        sub(pl, "size", [40, 40])
    for (bx, by, size, rgb) in extras:
        b = sub(w, "model", name=f"target_{bx:+.0f}_{by:+.0f}".replace("+", "p").replace("-", "m"))
        sub(b, "static", "true")
        pose(b, (bx, by, size[2] / 2))
        bl = sub(b, "link", name="link")
        for kind in ("visual", "collision"):
            el = sub(bl, kind, name=kind)
            sub(sub(sub(el, "geometry"), "box"), "size", size)
            if kind == "visual":
                material(el, rgb)
    if apartment:
        sc = sub(w, "scene")
        sub(sc, "ambient", [0.45, 0.45, 0.45, 1])
        sub(sc, "background", [0.7, 0.8, 0.9, 1])
        sub(sc, "shadows", "false")
        lights, wall_h = apartment_lights()
        for i, (lx, ly) in enumerate(lights):
            li = sub(w, "light", name=f"ceiling_light_{i + 1}", type="point")
            pose(li, (lx, ly, wall_h - 0.15))
            sub(li, "diffuse", [0.9, 0.88, 0.8, 1])
            sub(li, "specular", [0.1, 0.1, 0.1, 1])
            att = sub(li, "attenuation")
            for key, val in (("range", 8), ("constant", 0.4), ("linear", 0.1), ("quadratic", 0.02)):
                sub(att, key, val)
            sub(li, "cast_shadows", "false")
        inc = sub(w, "include")
        sub(inc, "uri", "model://apartment")
        sub(inc, "name", "apartment")
    model = build_model(w, mode, fc=fc)
    if apartment:
        p = model.find("pose")
        z0 = float(p.text.split()[2])
        p.text = " ".join(fmt(float(t)) for t in (APARTMENT_START[0], APARTMENT_START[1], z0, 0, 0, APARTMENT_START[2]))
    if altitude:
        d = derived()
        ac = sub(model, "plugin", filename="libcar-drone-altitude-control.so", name="car_drone::AltitudeControl")
        sub(ac, "mass", total_mass())
        sub(ac, "motor_constant", d["k"])
        sub(ac, "max_rot_velocity", d["wmax"])
    ET.indent(sdf, space="  ")
    return ET.ElementTree(sdf)


def write_tree(tree, path):
    path.parent.mkdir(exist_ok=True)
    tree.write(path, encoding="utf-8", xml_declaration=True)


def build_worlds():
    d = derived()
    targets = [(3, 0, [0.5, 0.5, 1.0], (.8, .3, .2)), (0, 2, [0.5, 0.5, 1.0], (.2, .6, .3)),
               (-2, 0, [0.5, 0.5, 1.0], (.2, .3, .8))]
    out = {
        "joint_test": world("joint_test", "fixed"),
        "sensor_test": world("sensor_test", "fixed", targets),
        "robot": world("robot", "free", fc=True),
        "flight": world("flight", "drone", fc=True),
        "lift_test": world("lift_test", "guided"),
        "altitude_test": world("altitude_test", "guided", altitude=True),
    }
    if (APARTMENT_DIR / "apartment" / "model.sdf").exists():
        out["apartment"] = world("apartment", "free", fc=True, apartment=True)
    else:
        print(f"(apartment world skipped: run python3 build_apartment.py in {APARTMENT_DIR})")
    for name, tree in out.items():
        write_tree(tree, WORLDS / f"{name}.sdf")
    # reusable free model
    msdf = ET.Element("sdf", version="1.9")
    build_model(msdf, "free")
    ET.indent(msdf, space="  ")
    write_tree(ET.ElementTree(msdf), ROOT / "car_drone" / "model.sdf")

    mass = total_mass()
    hover = math.sqrt(mass * G / (4 * d["k"]))
    params = dict(mass_kg=mass, gravity_m_s2=G, motor_constant_N_per_rad_s_squared=d["k"],
                  moment_constant_m=d["moment"], hover_rad_s=hover, hover_rpm=hover * 60 / (2 * math.pi),
                  max_rad_s=d["wmax"], max_rpm=d["wmax"] * 60 / (2 * math.pi),
                  max_thrust_per_motor_N=d["k"] * d["wmax"] ** 2,
                  thrust_to_weight=4 * d["k"] * d["wmax"] ** 2 / (mass * G),
                  battery_voltage_nominal_V=d["volts"], transform_time_s=d["t_transform"],
                  tilt_speed_rad_s=d["tilt_speed"], tilt_torque_Nm=d["tilt_torque"],
                  visual_slowdown=P["propulsion"]["visual_slowdown"], test_guide_travel_m=2.0,
                  control_topic="/car_drone/flight/motor_speed", rotor_order=P["rotors"]["order"],
                  wheel_radius_m=v(P["ground_drive"]["wheel_radius_m"]),
                  track_width_m=v(P["ground_drive"]["track_width_m"]),
                  max_wheel_speed_rad_s=v(P["ground_drive"]["max_wheel_speed_rad_s"]),
                  generated_by="build.py from robot_params.json")
    (ROOT / "flight_parameters.json").write_text(json.dumps(params, indent=2) + "\n")
    print("Built worlds:", ", ".join(out), "+ car_drone/model.sdf + flight_parameters.json")
    info(params)


def info(params=None):
    if params is None:
        params = json.loads((ROOT / "flight_parameters.json").read_text())
    p = params
    print(f"  Total mass            {p['mass_kg']:.2f} kg  (weight {p['mass_kg'] * G:.1f} N)")
    print(f"  Battery               {p['battery_voltage_nominal_V']:.1f} V nominal")
    print(f"  Motor constant k      {p['motor_constant_N_per_rad_s_squared']:.3e} N/(rad/s)^2")
    print(f"  Max speed / thrust    {p['max_rpm']:.0f} RPM, {p['max_thrust_per_motor_N']:.1f} N "
          f"({p['max_thrust_per_motor_N'] / G * 1000:.0f} g) per motor")
    print(f"  Hover                 {p['hover_rpm']:.0f} RPM per motor "
          f"({100 * p['hover_rad_s'] / p['max_rad_s']:.0f}% of max speed)")
    print(f"  Thrust-to-weight      {p['thrust_to_weight']:.2f}")
    print(f"  Transformation        {p['transform_time_s']:.1f} s per fold/unfold, "
          f"max torque {p['tilt_torque_Nm']:.1f} N·m")


def build_plugins():
    out = PLUGINS / "build"
    out.mkdir(exist_ok=True)
    flags = shlex.split(subprocess.check_output(
        ["pkg-config", "--cflags", "--libs", "gz-sim8", "gz-plugin2"], text=True))
    for src, lib in PLUGIN_SOURCES.items():
        subprocess.run(["g++", "-std=c++17", "-shared", "-fPIC", "-O2",
                        str(PLUGINS / src), "-o", str(out / lib)] + flags, check=True)
        print("Built", lib)


def main():
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what not in ("plugins", "worlds", "all", "info"):
        print(__doc__)
        raise SystemExit(1)
    if what == "info":
        return info()
    if what in ("plugins", "all"):
        build_plugins()
    if what in ("worlds", "all"):
        build_worlds()
    print("Restart Gazebo to load the changes.")


if __name__ == "__main__":
    main()
